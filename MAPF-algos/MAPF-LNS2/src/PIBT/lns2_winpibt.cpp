/*
 * winpibt.cpp
 *
 * Purpose: Enhanced LNS2_PREFIX_PIBT
 * Created by: Keisuke Okumura <okumura.k@coord.c.titech.ac.jp>
 */


#include "lns2_winpibt.h"
#include <algorithm>
#include "lns2_util.h"


LNS2_PREFIX_winPIBT::LNS2_PREFIX_winPIBT(LNS2_PREFIX_Problem* _P, int _w, bool _softmode)
  : LNS2_PREFIX_Solver(_P), w(_w), softmode(_softmode)
{
  init();
}

LNS2_PREFIX_winPIBT::LNS2_PREFIX_winPIBT(LNS2_PREFIX_Problem* _P, int _w, bool _softmode, std::mt19937* _MT)
  : LNS2_PREFIX_Solver(_P, _MT), w(_w), softmode(_softmode)
{
  init();
}

LNS2_PREFIX_winPIBT::~LNS2_PREFIX_winPIBT() {}

void LNS2_PREFIX_winPIBT::init() {
  G->setRegFlg(true);

  // initialize priroirty and paths
  int agentNum = A.size();
  for (int i = 0; i < agentNum; ++i) {
    epsilon.push_back((float)i / agentNum);
    eta.push_back(0);
    priority.push_back(epsilon[i] + eta[i]);
    PATHS.push_back({A[i]->getNode()});
    L.push_back(0);
  }
}

bool LNS2_PREFIX_winPIBT::solve() {
  solveStart();

  int t = 0;
  int t_sup = 0;
  int i, _w;

  while (!P->isSolved()) {
    allocate();
    updatePriority();
    std::vector<int> U(A.size());
    std::iota(U.begin(), U.end(), 0);
    std::sort(U.begin(), U.end(),
              [this] (int i, int j)
              {return this->priority[i] > this->priority[j];} );

    for (int j = 0; j < U.size(); ++j) {
      i = U[j];
      if (ell(i) <= t) {

        if (A[i]->hasTask()) {
          _w = w;
        } else {
          _w = 1;
        }

        if (j == 0) {
          winpibt(A[i], t + _w, softmode);
        } else {
          winpibt(A[i], std::min(t + _w, t_sup), softmode);
        }
      }

      if (j == 0) {
        t_sup = ell(i);
      } else {
        t_sup = std::min(t_sup, ell(i));
      }
    }

    // update path
    for (int i = 0; i < A.size(); ++i) A[i]->setNode(PATHS[i][t+1]);

    P->update();
    if(time_limit&&((fsec)(std::chrono::system_clock::now()-startT)).count()>time_limit){
      break;
    }

    ++t;
  }

  solveEnd();
  return P->isSolved();
}

void LNS2_PREFIX_winPIBT::allocate() {
  if (P->allocated()) return;
  auto T = P->getT();
  LNS2_PREFIX_Graph* _G = G;

  for (auto a : A) {
    if (a->hasTask()) continue;
    if (T.empty()) {
      a->releaseGoalOnly();
    } else {
      auto v = a->getNode();
      auto itr = std::min_element(T.begin(), T.end(),
                                  [v, _G] (LNS2_PREFIX_Task* t1, LNS2_PREFIX_Task* t2) {
                                    return _G->dist(t1->getG()[0], v)
                                      < _G->dist(t2->getG()[0], v);
                                  });
      a->setGoal((*itr)->getG()[0]);
    }
  }
}

int LNS2_PREFIX_winPIBT::ell(LNS2_PREFIX_PIBT_Agent* a) {
  return ell(a->getId());
}

int LNS2_PREFIX_winPIBT::ell(int id) {
  return L[id];
}

void LNS2_PREFIX_winPIBT::updateGoal(LNS2_PREFIX_PIBT_Agent* a) {
  // LNS2_PREFIX_Node* g;
  // if (a->hasGoal() && lastNode(a) == a->getGoal()) {
  //   if (a->hasTask()) {
  //     g = a->getTask()->getNext(lastNode(a));
  //     if (g) {
  //       a->setGoal(g);
  //     }
  //   }
  // }
}

bool LNS2_PREFIX_winPIBT::winpibt(LNS2_PREFIX_PIBT_Agent* a, int t_tmp, bool varphi)
{
  int l = ell(a);
  if (l >= t_tmp) return true;

  LNS2_PREFIX_Node* v;
  int i = a->getId();

  updateGoal(a);
  LNS2_PREFIX_Node* g = getGoal(a);

  if (varphi && lastNode(i) == g) {
    PATHS[i].push_back(g);
    L[i] += 1;
    return true;
  }

  int t_max = getTmax(t_tmp);

  LNS2_PREFIX_Nodes path = getPath(a, g, l, t_max);

  if (path.empty()) {
    v = PATHS[i][l];
    for (int _t = l + 1; _t <= t_tmp; ++_t) {
      PATHS[i].push_back(v);
    }
    L[i] = t_tmp;
    return false;
  }

  int _t = l + 1;

  // future information
  int t_dtmp = t_tmp;
  for (int j = _t; j <= t_tmp; ++j) {
    PATHS[i].push_back(path[j - l]);
    if (varphi && path[j - l] == g) {
      t_dtmp = j;
      break;
    }
  }

  while (_t <= t_dtmp) {
    v = PATHS[i][_t];
    L[i] = _t;

    auto itrA = findPITargetAgent(v, _t - 1);
    while (itrA != A.end()) {
      winpibt(*itrA, ell(*itrA) + 1, false);
      itrA = findPITargetAgent(v, _t - 1);
    }
    itrA = findPITargetAgent(v, _t);

    if (itrA != A.end()) {
      if (!winpibt(*itrA, _t, false)) {
        for (int j = _t; j <= t_dtmp; ++j) {
          PATHS[i].erase(PATHS[i].end() - 1);
        }
        L[i] = _t - 1;
        LNS2_PREFIX_Nodes newPath = getPath(a, g, _t - 1, t_max);

        if (newPath.empty()) {

          v = PATHS[i][_t - 1];
          for (int __t = _t; __t <= t_dtmp; ++__t) {
            PATHS[i].push_back(v);
          }
          L[i] = t_dtmp;

          return false;

        } else {

          t_dtmp = t_tmp;
          for (int j = _t; j <= t_dtmp; ++j) {
            PATHS[i].push_back(newPath[j - _t + 1]);
            if (varphi && newPath[j - _t + 1] == g) {
              t_dtmp = j;
              break;
            }
          }

          continue;
        }
      }
    }

    if (v == g) {
      if (varphi) return true;

      updateGoal(a);
      g = getGoal(a);
      if (_t < t_dtmp) {
        LNS2_PREFIX_Nodes newPath = getPath(a, g, _t, t_max);
        for (int j = _t + 1; j <= t_dtmp; ++j) {
          PATHS[i][j] = newPath[j - _t];
        }
      }
    }

    ++_t;
  }

  return true;
}

PIBT_Agents::iterator LNS2_PREFIX_winPIBT::findPITargetAgent(LNS2_PREFIX_Node* v, int t) {
  auto itr = std::find_if(A.begin(), A.end(),
                          [this, v, t] (LNS2_PREFIX_PIBT_Agent* b) {
                            int id = b->getId();
                            int j = this->ell(id);
                            if (j >= t) return false;
                            if (this->lastNode(id) != v) return false;
                            return true;
                          });
  return itr;
}

LNS2_PREFIX_Node* LNS2_PREFIX_winPIBT::lastNode(LNS2_PREFIX_PIBT_Agent* a) {
  return lastNode(a->getId());
}

LNS2_PREFIX_Node* LNS2_PREFIX_winPIBT::lastNode(int id) {
  return PATHS[id][ell(id)];
}

LNS2_PREFIX_Node* LNS2_PREFIX_winPIBT::getGoal(LNS2_PREFIX_PIBT_Agent* a) {
  if (a->hasGoal()) return a->getGoal();
  return lastNode(a);
}

LNS2_PREFIX_Nodes LNS2_PREFIX_winPIBT::getPath(LNS2_PREFIX_PIBT_Agent* a, LNS2_PREFIX_Node* _g, int t1, int t2) {
  if (t2 <= t1 || t2 <= ell(a)) {
    std::cout << "error@LNS2_PREFIX_winPIBT::getPath"
              << ", ell : " << ell(a)
              << ", t1 : " << t1
              << ", t2 : " << t2
              << "\n";
    std::exit(1);
  }

  int id = a->getId();
  LNS2_PREFIX_Node* _s = PATHS[a->getId()][t1];  // start pos
  LNS2_PREFIX_Nodes path, tmpPath, C;
  int f, g;
  std::string key;
  bool invalid = true;  // success or not

  boost::heap::fibonacci_heap<Fib_AN> OPEN;
  std::unordered_map<std::string,
                     boost::heap::fibonacci_heap<Fib_AN>::handle_type> SEARCHED;
  std::unordered_set<std::string> CLOSE;  // key
  AN* n = new AN { _s, t1, pathDist(_s, _g), nullptr };
  auto handle = OPEN.push(Fib_AN(n));
  key = getKey(n);
  SEARCHED.emplace(key, handle);

  while (!OPEN.empty()) {
    // argmin
    n = OPEN.top().node;

    // check goal
    if (n->g >= t2) {
      invalid = false;
      break;
    }

    // ==== fast implementation ====
    tmpPath = G->getPath(n->v, _g);
    while (n->g + tmpPath.size() - 1 < t2) tmpPath.push_back(_g);
    while (n->g + tmpPath.size() - 1 > t2) tmpPath.pop_back();
    if (checkValidPath(id, tmpPath, n->g, t2)) {
      tmpPath.erase(tmpPath.begin());
      for (auto v : tmpPath) n = new AN { v, n->g + 1, 0, n };
      invalid = false;
      break;
    }
    // =============================

    // update list
    OPEN.pop();
    CLOSE.emplace(getKey(n));

    // search neighbor
    C = G->neighbor(n->v);
    C.push_back(n->v);

    for (auto m : C) {
      g = n->g + 1;
      key = getKey(g, m);
      if (CLOSE.find(key) != CLOSE.end()) continue;

      // collision check
      tmpPath = { n->v, m };
      if (!checkValidPath(id, tmpPath, n->g, t2)) continue;

      f = g + pathDist(m, _g);
      auto itrS = SEARCHED.find(key);
      if (itrS == SEARCHED.end()) {  // new node
        AN* l = new AN { m, g, f, n };
        auto handle = OPEN.push(Fib_AN(l));
        SEARCHED.emplace(key, handle);
      } else {
        auto handle = itrS->second;
        AN* l = (*handle).node;
        if (l->f > f) {
          l->g = g;
          l->f = f;
          l->p = n;
        }
        OPEN.increase(handle);
      }
    }
  }

  // back tracking
  if (!invalid) {  // check failed or not
    while (n != nullptr) {
      path.push_back(n->v);
      n = n->p;
    }
    std::reverse(path.begin(), path.end());
  }

  return path;
}

bool LNS2_PREFIX_winPIBT::checkValidPath(int id, LNS2_PREFIX_Nodes &path, int t1, int t2) {
  int k;
  LNS2_PREFIX_Node *v1, *v2;

  for (int j = 1; j < path.size(); ++j) {
    v1 = path[j-1];
    v2 = path[j];
    for (int i = 0; i < A.size(); ++i) {
      if (id == i) continue;

      k = ell(i);
      for (int _t = j + t1 + 1; _t <= t2; ++_t) {
        if (k < _t) break;
        if (PATHS[i][_t] == v2) {  // vertex collision
          return false;
        }
      }

      if (PATHS[i].size() - 1 < j + t1) continue;
      if (PATHS[i][j + t1] == v2) {  // collision
        return false;
      }
      if (v1 == PATHS[i][j + t1] && v2 == PATHS[i][j + t1 - 1]) {
        return false;
      }

    }
  }

  return true;
}

int LNS2_PREFIX_winPIBT::getTmax(int t_tmp) {
  auto itrP = std::max_element(PATHS.begin(), PATHS.end(),
                               [] (LNS2_PREFIX_Nodes a, LNS2_PREFIX_Nodes b)
                               { return a.size() < b.size(); });
  int size = itrP->size() - 1;
  if (t_tmp > size) return t_tmp;
  return size;
}

void LNS2_PREFIX_winPIBT::updatePriority() {
  // update priority
  for (int i = 0; i < A.size(); ++i) {
    // hasTask & not reach to goal
    if (A[i]->isUpdated()) {
      eta[i] = 0;
    } else if (A[i]->hasTask() && (A[i]->getNode() != A[i]->getGoal())) {
      eta[i] += 1;
    } else {
      eta[i] = 0;
    }
    priority[i] = eta[i] + epsilon[i];
  }
}

std::string LNS2_PREFIX_winPIBT::logStr() {
  std::string str;
  str += "[solver] type:LNS2_PREFIX_winPIBT-" + std::to_string(w) + "\n";
  str += "[solver] softmode:" + std::to_string(softmode) + "\n";
  str += LNS2_PREFIX_Solver::logStr();
  return str;
}

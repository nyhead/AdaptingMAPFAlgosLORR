/*
 * mapf.cpp
 *
 * Purpose: LNS2_PREFIX_MAPF
 * Created by: Keisuke Okumura <okumura.k@coord.c.titech.ac.jp>
 */

#include "lns2_mapf.h"
#include "lns2_util.h"

LNS2_PREFIX_MAPF::LNS2_PREFIX_MAPF(LNS2_PREFIX_Graph* _G,
           PIBT_Agents _A,
           std::vector<LNS2_PREFIX_Task*> _T) : LNS2_PREFIX_Problem(_G, _A, _T)
{
  init();
}

LNS2_PREFIX_MAPF::LNS2_PREFIX_MAPF(LNS2_PREFIX_Graph* _G,
           PIBT_Agents _A,
           std::vector<LNS2_PREFIX_Task*> _T,
           std::mt19937* _MT) : LNS2_PREFIX_Problem(_G, _A, _T, _MT)
{
  init();
}

void LNS2_PREFIX_MAPF::init() {
  // error check
  if (A.size() != T_OPEN.size()) {
    std::cout << "error@LNS2_PREFIX_MAPF::init, this is not a LNS2_PREFIX_MAPF, |A| != |T|" << "\n";
    std::exit(1);
  }

  // allocation, t=0
  for (int i = 0; i < A.size(); ++i) {
    A[i]->setTask(T_OPEN[i]);
    A[i]->setGoal(A[i]->getTask()->getG()[0]);
    A[i]->updateHist();
  }
}

LNS2_PREFIX_MAPF::~LNS2_PREFIX_MAPF() {}

bool LNS2_PREFIX_MAPF::isSolved() {
  if (!T_OPEN.empty()) return false;
  return std::all_of(A.begin(), A.end(), [] (LNS2_PREFIX_PIBT_Agent* a) { return a->getGoal() == a->getNode(); });
}

void LNS2_PREFIX_MAPF::update() {
  ++timestep;

  for (auto a : A) {
    auto tau = a->getTask();
    if (tau) {  // if agent has a task
      tau->update(a->getNode());  // update task status
      if (tau->completed()) {  // if task is completed
        a->releaseTaskOnly();  // agent release task, not goal
        openToClose(tau, T_OPEN, T_CLOSE);
      }
    } else if (a->getNode() != a->getGoal()) {
      // create new task and assign
      LNS2_PREFIX_Task* newTau = new LNS2_PREFIX_Task(a->getGoal());
      a->setTask(newTau);
      a->setGoal(newTau->getG()[0]);
      T_OPEN.push_back(newTau);
    }
    a->updateHist();
  }
}

std::string LNS2_PREFIX_MAPF::logStr() {
  std::string str = LNS2_PREFIX_Problem::logStr();
  str += "[problem] type:LNS2_PREFIX_MAPF\n";
  str += "[problem] agentnum:" + std::to_string(A.size()) + "\n";
  str += G->logStr();
  for (auto tau : T_CLOSE) str += tau->logStr();

  int cnt;
  int pathsize;
  for (auto a : A) {
    auto hist = a->getHist();
    auto itr = hist.end() - 1;
    cnt = 0;
    while ((*itr)->v == a->getGoal()) {
      ++cnt;
      --itr;
    }
    pathsize = getTerminationTime() - cnt + 1;
    str += a->logStr();
    str += "size:" + std::to_string(pathsize) + "\n";
  }
  return str;
}

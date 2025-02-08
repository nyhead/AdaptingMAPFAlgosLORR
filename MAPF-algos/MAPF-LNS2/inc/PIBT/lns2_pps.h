/*
 * pps.h
 *
 * Purpose: Parallel Push & Swap
 * Created by: Keisuke Okumura <okumura.k@coord.c.titech.ac.jp>
 */

#pragma once
#include "lns2_solver.h"


enum RES { SUCCESS,
           FAIL,
           PAUSE };
enum CHECK { VALID, INVALID };
enum SWAPPHASE { GO_TARGET,
                 CLEARING,
                 EVAC_H,
                 EVAC_L,
                 SWAP_DONE };

struct S {
  int id;
  PIBT_Agents agents;  // priority : high priority, low priority
  LNS2_PREFIX_Node* lowOriginalNode;  // [low] original pos, [high] goal pos
  LNS2_PREFIX_Nodes esv;  // swap node candidates
  LNS2_PREFIX_Node* target;  // swap node, deg(target) >= 3
  LNS2_PREFIX_Node* origin;  // low pos when swap starts
  LNS2_PREFIX_Node* evacH;  // [high] evacuation node
  LNS2_PREFIX_Node* evacL;  // [low]  evacuation node
  LNS2_PREFIX_Nodes area;   // swap area, using case 3
  SWAPPHASE phase;  // phase
};

class LNS2_PREFIX_PPS : public LNS2_PREFIX_Solver {
private:
  PIBT_Agents pushers;  // pushers
  std::vector<S*> swapers;   // swapers
  PIBT_Agents pusherToSwaper;  // tmp
  PIBT_Agents swaperToPusher;  // tmp
  std::vector<S*> doneSwapers;  // tmp

  PIBT_Agents M;  // moved agents
  PIBT_Agents U;  // goal agents
  LNS2_PREFIX_Nodes L;   // reserved nodes
  PIBT_Agents H;  // previous pusher
  bool status;  // continue or not

  LNS2_PREFIX_Nodes goals;  // final goal
  std::vector<bool> isTmpGoals;  // has temp goal
  LNS2_PREFIX_Nodes deg3nodes;

  static int s_uuid;

  void init();

  RES SWAP(S* s);

  RES PUSH(LNS2_PREFIX_PIBT_Agent* c, bool swap);
  RES PUSH(LNS2_PREFIX_PIBT_Agent* c, LNS2_PREFIX_Nodes &T, bool swap);
  RES PUSH(S* s);

  RES FEASIBLE(LNS2_PREFIX_PIBT_Agent* c, LNS2_PREFIX_Nodes &pi, LNS2_PREFIX_Nodes& T, bool swap);
  RES FEASIBLE(S* s, LNS2_PREFIX_Nodes &pi);

  LNS2_PREFIX_Nodes SHORTEST_PATH(LNS2_PREFIX_Node* s, LNS2_PREFIX_Node* g);
  LNS2_PREFIX_Nodes SHORTEST_PATH(LNS2_PREFIX_PIBT_Agent* c, LNS2_PREFIX_Node* g);
  LNS2_PREFIX_Nodes SHORTEST_PATH(LNS2_PREFIX_Node* s, LNS2_PREFIX_Node* g, LNS2_PREFIX_Nodes prohibited);
  LNS2_PREFIX_Nodes SHORTEST_PATH(LNS2_PREFIX_PIBT_Agent* c, LNS2_PREFIX_Node* g, LNS2_PREFIX_Nodes& T);

  bool DEPEND(LNS2_PREFIX_Nodes piA, LNS2_PREFIX_Nodes piB);

  void SETUP_SWAP(LNS2_PREFIX_PIBT_Agent* c, LNS2_PREFIX_PIBT_Agent* a);

  bool CLEAR(S* s);

  void SWAP_PRIMITIVES(S* s);
  void FINISH_SWAP(S* s);

  void move(LNS2_PREFIX_PIBT_Agent* a, LNS2_PREFIX_Nodes &pi);
  void move(S* s, LNS2_PREFIX_Nodes &pi);

  bool reserved(LNS2_PREFIX_Node* v, PIBT_Agents &M);
  bool isFree(LNS2_PREFIX_Node* v);
  bool inS(LNS2_PREFIX_PIBT_Agent* a);
  S* getS(LNS2_PREFIX_PIBT_Agent* a);
  LNS2_PREFIX_Nodes getSortedEsv(LNS2_PREFIX_PIBT_Agent* c);

  CHECK CHECK_PRIORITY(S* s, LNS2_PREFIX_PIBT_Agent* a);
  CHECK CHECK_PRIORITY(LNS2_PREFIX_PIBT_Agent* c, LNS2_PREFIX_PIBT_Agent* a);
  CHECK CHECK_PRIORITY(S* sC, S* sA);

  RES FIND_NEW_VERTEX(S* s);

  CHECK CHECK_PUSHER(LNS2_PREFIX_PIBT_Agent* a);
  CHECK CHECK_SWAPER(S* s);
  CHECK CHECK_GOAL(LNS2_PREFIX_PIBT_Agent* a);

  void ADD_DONE_SWAPERS(S* s);
  LNS2_PREFIX_Nodes CLOSEST_EMPTY_VERTICLES(LNS2_PREFIX_PIBT_Agent* c);

public:
  LNS2_PREFIX_PPS(LNS2_PREFIX_Problem* _P);
  LNS2_PREFIX_PPS(LNS2_PREFIX_Problem* _P, std::mt19937* _MT);
  ~LNS2_PREFIX_PPS();

  bool solve();
  void update();

  std::string logStr();
};

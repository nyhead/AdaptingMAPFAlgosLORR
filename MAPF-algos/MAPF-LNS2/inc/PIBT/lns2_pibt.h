#pragma once

#include "lns2_solver.h"



class LNS2_PREFIX_PIBT : public LNS2_PREFIX_Solver {
protected:
  std::vector<float> epsilon;  // tie-breaker
  std::vector<int> eta;  // usually increment every step
  std::vector<float> priority;  // eta + epsilon

  void init();
  void allocate();

  virtual void updatePriority();
  LNS2_PREFIX_Nodes createCandidates(LNS2_PREFIX_PIBT_Agent* a, LNS2_PREFIX_Nodes CLOSE_NODE);
  LNS2_PREFIX_Nodes createCandidates(LNS2_PREFIX_PIBT_Agent* a, LNS2_PREFIX_Nodes CLOSE_NODE, LNS2_PREFIX_Node* tmp);
  bool priorityInheritance(LNS2_PREFIX_PIBT_Agent* a,
                           LNS2_PREFIX_Nodes& CLOSE_NODE,
                           PIBT_Agents& OPEN_AGENT,
                           std::vector<float>& PL);
  bool priorityInheritance(LNS2_PREFIX_PIBT_Agent* a,
                           LNS2_PREFIX_PIBT_Agent* aFrom,
                           LNS2_PREFIX_Nodes& CLOSE_NODE,
                           PIBT_Agents& OPEN_AGENT,
                           std::vector<float>& PL);
  virtual bool priorityInheritance(LNS2_PREFIX_PIBT_Agent* a,
                                   LNS2_PREFIX_Nodes C,
                                   LNS2_PREFIX_Nodes& CLOSE_NODE,
                                   PIBT_Agents& OPEN_AGENT,
                                   std::vector<float>& PL);
  virtual LNS2_PREFIX_Node* chooseNode(LNS2_PREFIX_PIBT_Agent* a, LNS2_PREFIX_Nodes C);
  void updateC(LNS2_PREFIX_Nodes& C, LNS2_PREFIX_Node* target, LNS2_PREFIX_Nodes CLOSE_NODE);

  float getDensity(LNS2_PREFIX_PIBT_Agent* a);  // density can be used as effective prioritization

public:
  LNS2_PREFIX_PIBT(LNS2_PREFIX_Problem* _P);
  LNS2_PREFIX_PIBT(LNS2_PREFIX_Problem* _P, std::mt19937* _MT);
  ~LNS2_PREFIX_PIBT();

  bool solve();
  virtual void update();

  virtual std::string logStr();
};

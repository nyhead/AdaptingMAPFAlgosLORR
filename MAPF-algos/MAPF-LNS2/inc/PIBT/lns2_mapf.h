#pragma once
#include "lns2_problem.h"


class LNS2_PREFIX_MAPF : public LNS2_PREFIX_Problem {
private:
  void init();

public:
  LNS2_PREFIX_MAPF(LNS2_PREFIX_Graph* _G,
       PIBT_Agents _A,
       std::vector<LNS2_PREFIX_Task*> _T);
  LNS2_PREFIX_MAPF(LNS2_PREFIX_Graph* _G,
       PIBT_Agents _A,
       std::vector<LNS2_PREFIX_Task*> _T,
       std::mt19937* _MT);
  ~LNS2_PREFIX_MAPF();
  bool isSolved();
  void update();
  bool allocated() { return true; }

  std::string logStr();
};

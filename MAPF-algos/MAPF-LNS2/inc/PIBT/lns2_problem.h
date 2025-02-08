#pragma once
#include "lns2_graph.h"
#include "lns2_pibt_agent.h"
#include "lns2_task.h"

using PIBT_Agents = std::vector<LNS2_PREFIX_PIBT_Agent*>;
// defined in LNS2_PREFIX_Graph.h
// using LNS2_PREFIX_Nodes = std::vector<LNS2_PREFIX_Node*>;
// using LNS2_PREFIX_Paths = std::vector<LNS2_PREFIX_Nodes>;

class LNS2_PREFIX_Problem {
protected:
  int timestep;
  int timesteplimit;
  LNS2_PREFIX_Graph *G;
  PIBT_Agents A;
  std::vector<LNS2_PREFIX_Task*> T_OPEN;   // open tasks
  std::vector<LNS2_PREFIX_Task*> T_CLOSE;  // close tasks

  std::mt19937* MT;

  void init();

public:
  LNS2_PREFIX_Problem(LNS2_PREFIX_Graph* _G, PIBT_Agents _A, std::vector<LNS2_PREFIX_Task*> _T);
  LNS2_PREFIX_Problem(LNS2_PREFIX_Graph* _G, PIBT_Agents _A);
  LNS2_PREFIX_Problem(LNS2_PREFIX_Graph* _G, PIBT_Agents _A, std::vector<LNS2_PREFIX_Task*> _T, std::mt19937* _MT);
  LNS2_PREFIX_Problem(LNS2_PREFIX_Graph* _G, PIBT_Agents _A, std::mt19937* _MT);

  virtual ~LNS2_PREFIX_Problem();

  virtual bool isSolved() { return false; }
  virtual void update() {}
  virtual bool allocated() { return false; }  // whether tasks are assigned beforehand?

  LNS2_PREFIX_Graph* getG() { return G; }
  PIBT_Agents getA() { return A; }
  std::vector<LNS2_PREFIX_Task*> getT() { return T_OPEN; }
  int getTerminationTime() { return timestep; }
  int getTimestep() { return timestep; }

  int getTimestepLimit() { return timesteplimit; }
  void setTimestepLimit(int _t) { timesteplimit = _t; }

  void assign(LNS2_PREFIX_Task* tau);
  virtual void setAutoAssignement(bool flg) {}

  // for visualization
  bool visual_showicon;
  std::string visual_icon;

  virtual std::string logStr();
};

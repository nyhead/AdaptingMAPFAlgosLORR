/*
 * winpibt.h
 *
 * Purpose: windowed LNS2_PREFIX_PIBT
 * Created by: Keisuke Okumura <okumura.k@coord.c.titech.ac.jp>
 */

#pragma once
#include "lns2_solver.h"


class LNS2_PREFIX_winPIBT : public LNS2_PREFIX_Solver {
protected:
  int w;  // window size
  bool softmode;
  LNS2_PREFIX_Paths PATHS;
  std::vector<int> L;
  std::vector<float> epsilon;
  std::vector<int> eta;
  std::vector<float> priority;

  int ell(LNS2_PREFIX_PIBT_Agent* a);
  int ell(int i);
  LNS2_PREFIX_Node* lastNode(LNS2_PREFIX_PIBT_Agent* a);
  LNS2_PREFIX_Node* lastNode(int id);
  void updateGoal(LNS2_PREFIX_PIBT_Agent* a);
  LNS2_PREFIX_Node* getGoal(LNS2_PREFIX_PIBT_Agent* a);
  PIBT_Agents::iterator findPITargetAgent(LNS2_PREFIX_Node* v, int t);
  int getTmax(int t_tmp);

  void init();
  void allocate();

  virtual bool winpibt(LNS2_PREFIX_PIBT_Agent* a, int t_tmp, bool varphi);

  LNS2_PREFIX_Nodes getPath(LNS2_PREFIX_PIBT_Agent* a, LNS2_PREFIX_Node* g, int t1, int t2);
  bool checkValidPath(int id, LNS2_PREFIX_Nodes &path, int t1, int t2);

  void updatePriority();

public:
  LNS2_PREFIX_winPIBT(LNS2_PREFIX_Problem* _P, int _w, bool _softmode);
  LNS2_PREFIX_winPIBT(LNS2_PREFIX_Problem* _P, int _w, bool _softmode, std::mt19937* _MT);
  ~LNS2_PREFIX_winPIBT();

  virtual bool solve();

  virtual std::string logStr();
};

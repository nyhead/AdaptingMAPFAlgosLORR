#pragma once

#include "lns2_problem.h"
#include <vector>
#include <algorithm>
#include <chrono>
#include <eigen3/Eigen/Core>
#include <unordered_map>
#include <unordered_set>
#include <boost/heap/fibonacci_heap.hpp>

typedef std::chrono::duration<float> fsec;



class LNS2_PREFIX_Solver {
private:
  double elapsedTime;

protected:
  LNS2_PREFIX_Problem* P;
  std::mt19937* MT;

  PIBT_Agents A;
  LNS2_PREFIX_Graph* G;

  Eigen::MatrixXi dists;

  void init();
  int getMaxLengthPaths(LNS2_PREFIX_Paths& paths);
  void formalizePath(LNS2_PREFIX_Paths& paths);
  int pathDist(LNS2_PREFIX_Node* v, LNS2_PREFIX_Node* u);
  int pathDist(LNS2_PREFIX_Node* s, LNS2_PREFIX_Node* g, LNS2_PREFIX_Nodes &prohibited);
  std::vector<PIBT_Agents> findAgentBlock();
  static std::string getKey(int t, LNS2_PREFIX_Node* v);
  static std::string getKey(AN* n);

  virtual void solveStart();
  virtual void solveEnd();
  std::chrono::system_clock::time_point startT;
  std::chrono::system_clock::time_point endT;
  double time_limit=0;

public:
  LNS2_PREFIX_Solver(LNS2_PREFIX_Problem* _P);
  LNS2_PREFIX_Solver(LNS2_PREFIX_Problem* _P, std::mt19937* _MT);
  ~LNS2_PREFIX_Solver();

  void WarshallFloyd();
  void setTimeLimit(double limit){this->time_limit=limit;};


    virtual bool solve() { return false; };
  double getElapsed() { return elapsedTime; };

  virtual std::string logStr();
};

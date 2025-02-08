/*
 * problem.cpp
 *
 * Purpose: Definition of LNS2_PREFIX_Problem
 * Created by: Keisuke Okumura <okumura.k@coord.c.titech.ac.jp>
 */

#include "lns2_problem.h"
#include "lns2_util.h"
#include <random>


LNS2_PREFIX_Problem::LNS2_PREFIX_Problem(LNS2_PREFIX_Graph* _G,
                 PIBT_Agents _A,
                 std::vector<LNS2_PREFIX_Task*> _T) : G(_G), A(_A), T_OPEN(_T){
  std::random_device seed_gen;
  MT = new std::mt19937(seed_gen());
  init();
}

LNS2_PREFIX_Problem::LNS2_PREFIX_Problem(LNS2_PREFIX_Graph* _G, PIBT_Agents _A) : G(_G), A(_A) {
  std::random_device seed_gen;
  MT = new std::mt19937(seed_gen());
  init();
}

LNS2_PREFIX_Problem::LNS2_PREFIX_Problem(LNS2_PREFIX_Graph* _G,
                 PIBT_Agents _A,
                 std::vector<LNS2_PREFIX_Task*> _T,
                 std::mt19937* _MT) : G(_G), A(_A), T_OPEN(_T), MT(_MT) {
  init();
}

LNS2_PREFIX_Problem::LNS2_PREFIX_Problem(LNS2_PREFIX_Graph* _G,
                 PIBT_Agents _A,
                 std::mt19937* _MT) : G(_G), A(_A), MT(_MT) {
  init();
}

void LNS2_PREFIX_Problem::init() {
  timestep = 0;
}

LNS2_PREFIX_Problem::~LNS2_PREFIX_Problem() {
  for (auto a : A) delete a;
  for (auto t : T_OPEN) delete t;
  for (auto t : T_CLOSE) delete t;
  A.clear();
  T_OPEN.clear();
}

void LNS2_PREFIX_Problem::assign(LNS2_PREFIX_Task* tau) {
  openToClose(tau, T_OPEN, T_CLOSE);
}

std::string LNS2_PREFIX_Problem::logStr() {
  return "[problem] timesteplimit:" + std::to_string(timesteplimit) + "\n";
}

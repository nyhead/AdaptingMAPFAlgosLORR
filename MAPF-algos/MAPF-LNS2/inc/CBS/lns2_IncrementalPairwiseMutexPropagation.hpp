#ifndef IPMP_H
#define IPMP_H

#include "lns2_MDD.h"
#include "lns2_SingleAgentSolver.h"

typedef std::vector <LNS2_PREFIX_Constraint> con_vec;

class LNS2_PREFIX_IPMutexPropagation{
private:
  LNS2_PREFIX_MDD* MDD_0;
  LNS2_PREFIX_MDD* MDD_1;
  int init_len_0;
  int init_len_1;
  int incr_limit;

  LNS2_PREFIX_SingleAgentSolver* search_engine_0;
  LNS2_PREFIX_SingleAgentSolver* search_engine_1;

  LNS2_PREFIX_ConstraintTable cons_0;
  LNS2_PREFIX_ConstraintTable cons_1;
public:
  LNS2_PREFIX_IPMutexPropagation(LNS2_PREFIX_MDD* MDD_0, LNS2_PREFIX_MDD* MDD_1,
                     LNS2_PREFIX_SingleAgentSolver* se_0, LNS2_PREFIX_SingleAgentSolver* se_1,
                     LNS2_PREFIX_ConstraintTable cons_0,
                     LNS2_PREFIX_ConstraintTable cons_1,
                     int incr_limit = 20
                     );

  std::pair<con_vec, con_vec> gen_constraints();

  int final_len_0;
  int final_len_1;


};

#endif

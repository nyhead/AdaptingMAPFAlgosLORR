#include "lns2_IncrementalPairwiseMutexPropagation.hpp"
#include "lns2_MDD.h"

class LNS2_PREFIX_MutexReasoning{
public:
	double accumulated_runtime = 0;
	LNS2_PREFIX_MutexReasoning(const LNS2_PREFIX_Instance& instance, const vector<LNS2_PREFIX_ConstraintTable>& initial_constraints) : 
		instance(instance), initial_constraints(initial_constraints) {}
	shared_ptr<LNS2_PREFIX_Conflict> run(int a1, int a2, LNS2_PREFIX_CBSNode& node, LNS2_PREFIX_MDD* mdd_1, LNS2_PREFIX_MDD* mdd_2);

	vector < LNS2_PREFIX_SingleAgentSolver* > search_engines;  // used to find (single) agents' paths and mdd

private:
  const LNS2_PREFIX_Instance& instance;
  const vector<LNS2_PREFIX_ConstraintTable>& initial_constraints;
  // TODO using MDDs from cache
  // A problem can be whether the modified LNS2_PREFIX_MDD still being safe for other modules..

  // (cons_hasher_0, cons_hasher_1) -> LNS2_PREFIX_Constraint
  // Invariant: cons_hasher_0.a < cons_hasher_1.a
  unordered_map<LNS2_PREFIX_ConstraintsHasher,
                unordered_map<LNS2_PREFIX_ConstraintsHasher, shared_ptr<LNS2_PREFIX_Conflict>, LNS2_PREFIX_ConstraintsHasher::Hasher, LNS2_PREFIX_ConstraintsHasher::EqNode>,
                LNS2_PREFIX_ConstraintsHasher::Hasher, LNS2_PREFIX_ConstraintsHasher::EqNode
                > lookupTable;

  shared_ptr<LNS2_PREFIX_Conflict> findMutexConflict(int a1, int a2, LNS2_PREFIX_CBSNode& node, LNS2_PREFIX_MDD* mdd_1, LNS2_PREFIX_MDD* mdd_2);
};

// other TODOs
// TODO duplicated cardinal test in classify conflicts

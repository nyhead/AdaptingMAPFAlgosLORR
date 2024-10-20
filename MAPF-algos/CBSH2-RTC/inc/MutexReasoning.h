#pragma once

#include "IncrementalPairwiseMutexPropagation.hpp"
#include "ConstraintPropagation.h"
#include "MDD.h"

class MutexReasoning{
public:
	double max_bc_runtime = 0;
	double max_bc_flow_runtime = 0;
	double accumulated_runtime = 0;
	MutexReasoning(const Instance& instance, const vector<ConstraintTable>& initial_constraints):
		instance(instance), initial_constraints(initial_constraints) {}
	shared_ptr<CBSConflict> run(const vector<CBSCommonNamespace::Path*> & paths, int a1, int a2, CBSNode& node, MDD* mdd_1, MDD* mdd_2);

	vector<SingleAgentSolver*> search_engines;  // used to find (single) agents' paths and mdd

private:

  void cache_constraint(ConstraintsHasher & c1, ConstraintsHasher & c2, shared_ptr<CBSConflict> constraint);
  shared_ptr<CBSConflict> find_applicable_constraint(ConstraintsHasher & c1, ConstraintsHasher & c2, const vector<CBSCommonNamespace::Path*> & paths);
  bool has_constraint(ConstraintsHasher & c1, ConstraintsHasher & c2);


  bool constraint_applicable(const vector<CBSCommonNamespace::Path*> & paths, shared_ptr<CBSConflict> conflict);
  bool constraint_applicable(const vector<CBSCommonNamespace::Path*> & paths, list<CBSConstraint>& constraint);
  const Instance& instance;
  const vector<ConstraintTable>& initial_constraints;
  // TODO using MDDs from cache
  // A problem can be whether the modified MDD still being safe for other modules..

  // (cons_hasher_0, cons_hasher_1) -> Constraint
  // Invariant: cons_hasher_0.a < cons_hasher_1.a
  unordered_map<ConstraintsHasher,
                unordered_map<ConstraintsHasher, std::list<shared_ptr<CBSConflict>>, ConstraintsHasher::Hasher, ConstraintsHasher::EqNode>,
                ConstraintsHasher::Hasher, ConstraintsHasher::EqNode
                > lookupTable;

  shared_ptr<CBSConflict> findMutexConflict(const vector<CBSCommonNamespace::Path*> & paths, int a1, int a2, CBSNode& node, MDD* mdd_1, MDD* mdd_2);
};

// other TODOs
// TODO duplicated cardinal test in classify conflicts

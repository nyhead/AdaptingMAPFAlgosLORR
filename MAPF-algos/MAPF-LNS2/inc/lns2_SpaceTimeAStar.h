#pragma once
#include "lns2_SingleAgentSolver.h"


class LNS2_PREFIX_AStarNode: public LNS2_PREFIX_LLNode
{
public:
	// define a typedefs for handles to the heaps (allow up to quickly update a node in the heap)
	typedef pairing_heap< LNS2_PREFIX_AStarNode*, compare<LNS2_PREFIX_LLNode::compare_node> >::handle_type open_handle_t;
	typedef pairing_heap< LNS2_PREFIX_AStarNode*, compare<LNS2_PREFIX_LLNode::secondary_compare_node> >::handle_type focal_handle_t;
	open_handle_t open_handle;
	focal_handle_t focal_handle;

	LNS2_PREFIX_AStarNode() : LNS2_PREFIX_LLNode() {}
    LNS2_PREFIX_AStarNode(const LNS2_PREFIX_AStarNode& other) : LNS2_PREFIX_LLNode(other) {} // copy everything except for handles
	LNS2_PREFIX_AStarNode(int loc, int g_val, int h_val, LNS2_PREFIX_LLNode* parent, int timestep, int num_of_conflicts) :
		LNS2_PREFIX_LLNode(loc, g_val, h_val, parent, timestep, num_of_conflicts) {}


	~LNS2_PREFIX_AStarNode() {}

	// The following is used by for generating the hash value of a nodes
	struct NodeHasher
	{
		size_t operator()(const LNS2_PREFIX_AStarNode* n) const
		{
			size_t loc_hash = std::hash<int>()(n->location);
			size_t timestep_hash = std::hash<int>()(n->timestep);
			return (loc_hash ^ (timestep_hash << 1));
		}
	};

	// The following is used for checking whether two nodes are equal
	// we say that two nodes, s1 and s2, are equal if
	// both are non-NULL and agree on the id and timestep
	struct eqnode
	{
		bool operator()(const LNS2_PREFIX_AStarNode* s1, const LNS2_PREFIX_AStarNode* s2) const
		{
			return (s1 == s2) || (s1 && s2 &&
                        s1->location == s2->location &&
                        s1->timestep == s2->timestep &&
						s1->wait_at_goal == s2->wait_at_goal &&
						s1->is_goal == s2->is_goal);
		}
	};
};


class LNS2_PREFIX_SpaceTimeAStar: public LNS2_PREFIX_SingleAgentSolver
{
public:
    // find path by time-space A* search
    // Returns a shortest path that does not collide with paths in the path table
    //LNS2_PREFIX_Path findOptimalPath(const LNS2_PREFIX_PathTable& path_table);
    //LNS2_PREFIX_Path findOptimalPath(const LNS2_PREFIX_ConstraintTable& constraint_table, const PathTableWC& path_table);
	// find path by time-space A* search
	// Returns a shortest path that satisfies the constraints of the give node  while
	// minimizing the number of internal conflicts (that is conflicts with known_paths for other agents found so far).
	// lowerbound is an underestimation of the length of the path in order to speed up the search.
	LNS2_PREFIX_Path findOptimalPath(const LNS2_PREFIX_HLNode& node, const LNS2_PREFIX_ConstraintTable& initial_constraints,
						const vector<LNS2_PREFIX_Path*>& paths, int agent, int lower_bound);

    // find path by time-space A* search
    // Returns a path that satisfies the constraint_table while
    // minimizing the number of conflicts with constraint_table, breaking ties by the path length.
    LNS2_PREFIX_Path findPath(const LNS2_PREFIX_ConstraintTable& constraint_table);

	pair<LNS2_PREFIX_Path, int> findSuboptimalPath(const LNS2_PREFIX_HLNode& node, const LNS2_PREFIX_ConstraintTable& initial_constraints,
		const vector<LNS2_PREFIX_Path*>& paths, int agent, int lowerbound, double w);  // return the path and the lowerbound


    int getTravelTime(int start, int end, const LNS2_PREFIX_ConstraintTable& constraint_table, int upper_bound);

	string getName() const { return "AStar"; }

	LNS2_PREFIX_SpaceTimeAStar(const LNS2_PREFIX_Instance& instance, int agent):
		LNS2_PREFIX_SingleAgentSolver(instance, agent) {}

private:
	// define typedefs and handles for heap
	typedef pairing_heap< LNS2_PREFIX_AStarNode*, compare<LNS2_PREFIX_AStarNode::compare_node> > heap_open_t;
	typedef pairing_heap< LNS2_PREFIX_AStarNode*, compare<LNS2_PREFIX_AStarNode::secondary_compare_node> > heap_focal_t;
	heap_open_t open_list;
	heap_focal_t focal_list;

	// define typedef for hash_map
	typedef unordered_set<LNS2_PREFIX_AStarNode*, LNS2_PREFIX_AStarNode::NodeHasher, LNS2_PREFIX_AStarNode::eqnode> hashtable_t;
	hashtable_t allNodes_table;

	// Updates the path datamember
	void updatePath(const LNS2_PREFIX_LLNode* goal, vector<LNS2_PREFIX_PathEntry> &path);
	void updateFocalList();
	inline LNS2_PREFIX_AStarNode* popNode();
	inline void pushNode(LNS2_PREFIX_AStarNode* node);
	void releaseNodes();

};

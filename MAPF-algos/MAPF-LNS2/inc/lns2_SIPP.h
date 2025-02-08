#pragma once
#include <boost/functional/hash.hpp>
#include "lns2_SingleAgentSolver.h"
#include "lns2_ReservationTable.h"

class LNS2_PREFIX_SIPPNode: public LNS2_PREFIX_LLNode
{
public:
	// define a typedefs for handles to the heaps (allow up to quickly update a node in the heap)
	typedef boost::heap::pairing_heap< LNS2_PREFIX_SIPPNode*, compare<LNS2_PREFIX_SIPPNode::compare_node> >::handle_type open_handle_t;
	typedef boost::heap::pairing_heap< LNS2_PREFIX_SIPPNode*, compare<LNS2_PREFIX_SIPPNode::secondary_compare_node> >::handle_type focal_handle_t;
	open_handle_t open_handle;
	focal_handle_t focal_handle;
	int high_generation; // the upper bound with respect to generation
    int high_expansion; // the upper bound with respect to expansion
	bool collision_v;
    LNS2_PREFIX_SIPPNode() : LNS2_PREFIX_LLNode() {}
	LNS2_PREFIX_SIPPNode(int loc, int g_val, int h_val, LNS2_PREFIX_SIPPNode* parent, int timestep, int high_generation, int high_expansion,
	        bool collision_v, int num_of_conflicts) :
            LNS2_PREFIX_LLNode(loc, g_val, h_val, parent, timestep, num_of_conflicts), high_generation(high_generation),
            high_expansion(high_expansion), collision_v(collision_v) {}
	// LNS2_PREFIX_SIPPNode(const LNS2_PREFIX_SIPPNode& other): LNS2_PREFIX_LLNode(other), high_generation(other.high_generation), high_expansion(other.high_expansion),
        //                              collision_v(other.collision_v) {}
	~LNS2_PREFIX_SIPPNode() {}

	void copy(const LNS2_PREFIX_SIPPNode& other) // copy everything except for handles
    {
	    LNS2_PREFIX_LLNode::copy(other);
        high_generation = other.high_generation;
        high_expansion = other.high_expansion;
        collision_v = other.collision_v;
    }
	// The following is used by for generating the hash value of a nodes
	struct NodeHasher
	{
		std::size_t operator()(const LNS2_PREFIX_SIPPNode* n) const
		{
            size_t seed = 0;
            boost::hash_combine(seed, n->location);
            boost::hash_combine(seed, n->high_generation);
            return seed;
		}
	};

	// The following is used for checking whether two nodes are equal
	// we say that two nodes, s1 and s2, are equal if
	// both are non-NULL and agree on the id and timestep
	struct eqnode
	{
		bool operator()(const LNS2_PREFIX_SIPPNode* n1, const LNS2_PREFIX_SIPPNode* n2) const
		{
			return (n1 == n2) ||
			            (n1 && n2 && n1->location == n2->location &&
				        n1->wait_at_goal == n2->wait_at_goal &&
				        n1->is_goal == n2->is_goal &&
                         n1->high_generation == n2->high_generation);
                        //max(n1->timestep, n2->timestep) <
                        //min(get<1>(n1->interval), get<1>(n2->interval))); //overlapping time intervals
		}
	};
};

class LNS2_PREFIX_SIPP: public LNS2_PREFIX_SingleAgentSolver
{
public:

    // find path by LNS2_PREFIX_SIPP
	// Returns a shortest path that satisfies the constraints of the give node  while
	// minimizing the number of internal conflicts (that is conflicts with known_paths for other agents found so far).
	// lowerbound is an underestimation of the length of the path in order to speed up the search.
    //LNS2_PREFIX_Path findOptimalPath(const LNS2_PREFIX_PathTable& path_table) {return LNS2_PREFIX_Path(); } // TODO: To implement
    //LNS2_PREFIX_Path findOptimalPath(const LNS2_PREFIX_ConstraintTable& constraint_table, const PathTableWC& path_table);
	LNS2_PREFIX_Path findOptimalPath(const LNS2_PREFIX_HLNode& node, const LNS2_PREFIX_ConstraintTable& initial_constraints,
		const vector<LNS2_PREFIX_Path*>& paths, int agent, int lowerbound);
	pair<LNS2_PREFIX_Path, int> findSuboptimalPath(const LNS2_PREFIX_HLNode& node, const LNS2_PREFIX_ConstraintTable& initial_constraints,
		const vector<LNS2_PREFIX_Path*>& paths, int agent, int lowerbound, double w);  // return the path and the lowerbound
    LNS2_PREFIX_Path findPath(const LNS2_PREFIX_ConstraintTable& constraint_table); // return A path that minimizes collisions, breaking ties by cost
    int getTravelTime(int start, int end, const LNS2_PREFIX_ConstraintTable& constraint_table, int upper_bound);

	string getName() const { return "LNS2_PREFIX_SIPP"; }

	LNS2_PREFIX_SIPP(const LNS2_PREFIX_Instance& instance, int agent):
		LNS2_PREFIX_SingleAgentSolver(instance, agent) {}

private:
	// define typedefs and handles for heap
	typedef boost::heap::pairing_heap< LNS2_PREFIX_SIPPNode*, boost::heap::compare<LNS2_PREFIX_LLNode::compare_node> > heap_open_t;
	typedef boost::heap::pairing_heap< LNS2_PREFIX_SIPPNode*, boost::heap::compare<LNS2_PREFIX_LLNode::secondary_compare_node> > heap_focal_t;
	heap_open_t open_list;
	heap_focal_t focal_list;

	// define typedef for hash_map
	typedef boost::unordered_map<LNS2_PREFIX_SIPPNode*, list<LNS2_PREFIX_SIPPNode*>, LNS2_PREFIX_SIPPNode::NodeHasher, LNS2_PREFIX_SIPPNode::eqnode> hashtable_t;
    hashtable_t allNodes_table;
    list<LNS2_PREFIX_SIPPNode*> useless_nodes;
    // LNS2_PREFIX_Path findNoCollisionPath(const LNS2_PREFIX_ConstraintTable& constraint_table);

    void updatePath(const LNS2_PREFIX_LLNode* goal, std::vector<LNS2_PREFIX_PathEntry> &path);

	inline void pushNodeToOpenAndFocal(LNS2_PREFIX_SIPPNode* node);
    inline void pushNodeToFocal(LNS2_PREFIX_SIPPNode* node);
    inline void eraseNodeFromLists(LNS2_PREFIX_SIPPNode* node);
	void updateFocalList();
	void releaseNodes();
    bool dominanceCheck(LNS2_PREFIX_SIPPNode* new_node);
	void printSearchTree() const;
};


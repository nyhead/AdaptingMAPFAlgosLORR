#pragma once
#include "lns2_CBS.h"
#include "lns2_ECBSNode.h"


class LNS2_PREFIX_ECBS : public LNS2_PREFIX_CBS
{
public:
	LNS2_PREFIX_ECBS(const LNS2_PREFIX_Instance& instance, bool sipp, int screen) : LNS2_PREFIX_CBS(instance, sipp, screen) {}
    LNS2_PREFIX_ECBS(vector<LNS2_PREFIX_SingleAgentSolver*>& search_engines, int screen,
         const LNS2_PREFIX_PathTable* path_table = nullptr) : LNS2_PREFIX_CBS(search_engines, screen, path_table) {}
    ~LNS2_PREFIX_ECBS();
	////////////////////////////////////////////////////////////////////////////////////////////
	// Runs the algorithm until the problem is solved or time is exhausted 
	bool solve(double time_limit, int cost_lowerbound = 0);

	LNS2_PREFIX_ECBSNode* getGoalNode() { return goal_node; }
    void updatePaths(LNS2_PREFIX_ECBSNode* curr);
	void clear();
private:
    //LNS2_PREFIX_ECBSNode* dummy_start = nullptr;
    LNS2_PREFIX_ECBSNode* goal_node = nullptr;

	vector<int> min_f_vals; // lower bounds of the cost of the shortest path
	vector< pair<LNS2_PREFIX_Path, int> > paths_found_initially;  // contain initial paths found

	pairing_heap< LNS2_PREFIX_ECBSNode*, compare<LNS2_PREFIX_ECBSNode::compare_node_by_f> > cleanup_list; // it is called open list in LNS2_PREFIX_ECBS
	pairing_heap< LNS2_PREFIX_ECBSNode*, compare<LNS2_PREFIX_ECBSNode::compare_node_by_inadmissible_f> > open_list; // this is used for EES
	pairing_heap< LNS2_PREFIX_ECBSNode*, compare<LNS2_PREFIX_ECBSNode::compare_node_by_d> > focal_list; // this is ued for both LNS2_PREFIX_ECBS and EES

	void adoptBypass(LNS2_PREFIX_ECBSNode* curr, LNS2_PREFIX_ECBSNode* child, const vector<int>& fmin_copy);

	// node operators
	void pushNode(LNS2_PREFIX_ECBSNode* node);
	LNS2_PREFIX_ECBSNode* selectNode();
	bool reinsertNode(LNS2_PREFIX_ECBSNode* node);
    void releaseNodes();

	 // high level search
	bool generateChild(LNS2_PREFIX_ECBSNode* child, LNS2_PREFIX_ECBSNode* curr);
	bool generateRoot();
	bool findPathForSingleAgent(LNS2_PREFIX_ECBSNode*  node, int ag);
	void classifyConflicts(LNS2_PREFIX_ECBSNode &node);
	void computeConflictPriority(shared_ptr<LNS2_PREFIX_Conflict>& con, LNS2_PREFIX_ECBSNode& node);

	//update information
	void printPaths() const;
};
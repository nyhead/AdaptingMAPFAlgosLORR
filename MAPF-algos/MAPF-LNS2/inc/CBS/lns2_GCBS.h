#pragma once
#include "lns2_GCBSNode.h"
#include "lns2_SpaceTimeAStar.h"


class LNS2_PREFIX_GCBS
{
public:
    bool randomRoot = false; // randomize the order of the agents in the root CT node

    /////////////////////////////////////////////////////////////////////////////////////
    // stats
    double runtime = 0;
    double runtime_generate_child = 0; // runtimr of generating child nodes
    double runtime_build_CT = 0; // runtimr of building constraint table
    double runtime_build_CAT = 0; // runtime of building conflict avoidance table
    double runtime_path_finding = 0; // runtime of finding paths for single agents
    double runtime_detect_conflicts = 0;

    uint64_t num_target_conflicts = 0;
    uint64_t num_standard_conflicts = 0;
    uint64_t num_adopt_bypass = 0; // number of times when adopting bypasses
    uint64_t num_HL_expanded = 0;
    uint64_t num_HL_generated = 0;

    LNS2_PREFIX_GCBSNode* best_node = nullptr;
    vector<LNS2_PREFIX_Path*> paths;

    /////////////////////////////////////////////////////////////////////////////////////////
    // set params
    void setTargetReasoning(bool t) { target_reasoning = t; }
    void setDisjointSplitting(bool d) { disjoint_splitting = d; }
    void setBypass(bool b) { bypass = b; } // 2-agent solver for heuristic calculation does not need bypass strategy.
    void setSavingStats(bool s) { save_stats = s; }

    ////////////////////////////////////////////////////////////////////////////////////////////
    // Runs the algorithm until the problem is solved or time is exhausted
    bool solve(double time_limit);
    void updatePaths(LNS2_PREFIX_GCBSNode* curr);

    LNS2_PREFIX_GCBS(vector<LNS2_PREFIX_SingleAgentSolver*>& search_engines, int screen,
         const vector<LNS2_PREFIX_PathTable>* path_tables);
    ~LNS2_PREFIX_GCBS();

    // Save results
    void saveResults(const string &fileName, const string &instanceName) const;

    void clear(); // used for rapid random  restart

private:
    bool target_reasoning;  // using target reasoning
    bool disjoint_splitting;  // disjoint splitting
    bool bypass; // using Bypass1
    bool save_stats;

    list<LNS2_PREFIX_GCBSNode*> allNodes_table;
    const vector<LNS2_PREFIX_PathTable>* path_tables;

    pairing_heap< LNS2_PREFIX_GCBSNode*, compare<LNS2_PREFIX_GCBSNode::compare_node_by_d> > focal_list;

    int screen;
    double time_limit = -1;
    int collision_upperbound = MAX_COST;
    clock_t start;
    int num_of_agents;

    string getSolverName() const;

    // vector<LNS2_PREFIX_Path> paths_found_initially;  // contain initial paths found
    // vector<LNS2_PREFIX_MDD*> mdds_initially;  // contain initial paths found
    vector < LNS2_PREFIX_SingleAgentSolver* > search_engines;  // used to find (single) agents' paths and mdd

    void addConstraints(const LNS2_PREFIX_GCBSNode* curr, LNS2_PREFIX_GCBSNode* child1, LNS2_PREFIX_GCBSNode* child2) const;
    set<int> getInvalidAgents(const list<LNS2_PREFIX_Constraint>& constraints); // return agents that violates the constraints
    //conflicts
    void findConflicts(LNS2_PREFIX_GCBSNode& curr);
    void findConflicts(LNS2_PREFIX_GCBSNode& curr, int a1, int a2);
    shared_ptr<LNS2_PREFIX_Conflict> chooseConflict(const LNS2_PREFIX_GCBSNode &node) const;
    static void copyConflicts(const list<shared_ptr<LNS2_PREFIX_Conflict>>& conflicts,
                              list<shared_ptr<LNS2_PREFIX_Conflict>>& copy, const list<int>& excluded_agent);

    inline void releaseNodes();

    // print and save
    void printResults() const;
    static void printConflicts(const LNS2_PREFIX_GCBSNode &curr) ;

    bool validateSolution() const;
    inline int getAgentLocation(int agent_id, size_t timestep) const;

    vector<int> shuffleAgents() const;  //generate random permutation of agent indices



    // node operators
    inline void pushNode(LNS2_PREFIX_GCBSNode* node);
    LNS2_PREFIX_GCBSNode* selectNode();
    inline bool reinsertNode(LNS2_PREFIX_GCBSNode* node);

    bool terminate();

    // high level search
    bool generateChild(LNS2_PREFIX_GCBSNode* child, LNS2_PREFIX_GCBSNode* curr);
    bool generateRoot();
    bool findPathForSingleAgent(LNS2_PREFIX_GCBSNode* node, int ag);

    void printPaths() const;
};

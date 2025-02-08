#pragma once
#include "lns2_SingleAgentSolver.h"
#include "lns2_ECBSNode.h"


class LNS2_PREFIX_MDDNode
{
public:
	LNS2_PREFIX_MDDNode(int currloc, LNS2_PREFIX_MDDNode* parent)
	{
		location = currloc; 
		if(parent == nullptr)
			level = 0;
		else
		{
			level = parent->level + 1;
			parents.push_back(parent);
		}
	}
	LNS2_PREFIX_MDDNode(int location, int t): location(location), level(t) {}
	int location;
	int level;
  int cost; // minimum cost of path traversing this LNS2_PREFIX_MDD node

	bool operator == (const LNS2_PREFIX_MDDNode & node) const
	{
		return (this->location == node.location) && (this->level == node.level);
	}


	list<LNS2_PREFIX_MDDNode*> children;
	list<LNS2_PREFIX_MDDNode*> parents;
};

class LNS2_PREFIX_MDD
{
private:
    const LNS2_PREFIX_SingleAgentSolver* solver;

public:
	vector<list<LNS2_PREFIX_MDDNode*>> levels;

	bool buildMDD(const LNS2_PREFIX_ConstraintTable& ct,
		int num_of_levels, const LNS2_PREFIX_SingleAgentSolver* solver); // build mdd of given levels
	bool buildMDD(LNS2_PREFIX_ConstraintTable& ct, const LNS2_PREFIX_SingleAgentSolver* solver); // build minimal LNS2_PREFIX_MDD
	// bool buildMDD(const std::vector <std::list< std::pair<int, int> > >& constraints, int numOfLevels,
	// 	int start_location, const int* moves_offset, const std::vector<int>& my_heuristic, int map_size, int num_col);

	LNS2_PREFIX_MDDNode* find(int location, int level) const;
	void deleteNode(LNS2_PREFIX_MDDNode* node);
	void clear();
	// bool isConstrained(int curr_id, int next_id, int next_timestep, const std::vector< std::list< std::pair<int, int> > >& cons) const;

    void increaseBy(const LNS2_PREFIX_ConstraintTable&ct, int dLevel, LNS2_PREFIX_SingleAgentSolver* solver);
    LNS2_PREFIX_MDDNode* goalAt(int level);
    void printNodes() const;

	LNS2_PREFIX_MDD()= default;;
	LNS2_PREFIX_MDD(const LNS2_PREFIX_MDD & cpy);
	~LNS2_PREFIX_MDD();
};

std::ostream& operator<<(std::ostream& os, const LNS2_PREFIX_MDD& mdd);

class SyncMDDNode
{
public:
	SyncMDDNode(int currloc, SyncMDDNode* parent)
	{
		location = currloc;
		if (parent != nullptr)
		{
			//level = parent->level + 1;
			parents.push_back(parent);
		}
		//parent = NULL;
	}
	int location;
	//int level;

	bool operator == (const SyncMDDNode & node) const
	{
		return (this->location == node.location);
	}


	list<SyncMDDNode*> children;
	list<SyncMDDNode*> parents;
	list<const LNS2_PREFIX_MDDNode*> coexistingNodesFromOtherMdds;

};


class LNS2_PREFIX_SyncMDD
{
public:
	vector<list<SyncMDDNode*>> levels;

	SyncMDDNode* find(int location, int level) const;
	void deleteNode(SyncMDDNode* node, int level);
	void clear();

	explicit LNS2_PREFIX_SyncMDD(const LNS2_PREFIX_MDD & cpy);
	~LNS2_PREFIX_SyncMDD();
};

class LNS2_PREFIX_MDDTable
{
public:
	double accumulated_runtime = 0;  // runtime of building MDDs
	uint64_t num_released_mdds = 0; // number of released MDDs ( to save memory)

	LNS2_PREFIX_MDDTable(const vector<LNS2_PREFIX_ConstraintTable>& initial_constraints,
						const vector<LNS2_PREFIX_SingleAgentSolver*>& search_engines):
		initial_constraints(initial_constraints), search_engines(search_engines) {}
	
	void init(int number_of_agents)
	{
		lookupTable.resize(number_of_agents);
	}
	~LNS2_PREFIX_MDDTable() { clear(); }

	LNS2_PREFIX_MDD* findMDD(LNS2_PREFIX_HLNode& node, int agent) const;
	LNS2_PREFIX_MDD * getMDD(LNS2_PREFIX_HLNode& node, int agent, size_t mdd_levels);
	// void findSingletons(LNS2_PREFIX_HLNode& node, int agent, LNS2_PREFIX_Path& path);
	void clear();
private:
	int max_num_of_mdds = 10000; // per agent

	vector<unordered_map<LNS2_PREFIX_ConstraintsHasher, LNS2_PREFIX_MDD*, 
		LNS2_PREFIX_ConstraintsHasher::Hasher, LNS2_PREFIX_ConstraintsHasher::EqNode> >lookupTable;

	const vector<LNS2_PREFIX_ConstraintTable>& initial_constraints;
	const vector<LNS2_PREFIX_SingleAgentSolver*>& search_engines;
	void releaseMDDMemory(int id);
};

unordered_map<int, LNS2_PREFIX_MDDNode*> collectMDDlevel(LNS2_PREFIX_MDD* mdd, int i);

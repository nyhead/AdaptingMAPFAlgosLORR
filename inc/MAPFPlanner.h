#pragma once
#include <ctime>
#include "SharedEnv.h"
#include "ActionModel.h"
#include "CBS.h"

#undef MAX_TIMESTEP
class MAPFPlanner
{
public:
    SharedEnvironment* env;
	MAPFPlanner(SharedEnvironment* env): env(env){};
    MAPFPlanner(){env = new SharedEnvironment();};
	virtual ~MAPFPlanner() {delete env;};
	void getActions(vector<Action> & actions);

    virtual void initialize(int preprocess_time_limit);

    // return next states for all agents
    virtual void plan(int time_limit, std::vector<Action> & plan);
	void CBSplan(int limit, std::vector<Action> & actions);
	bool check = false;

	int CBS_TIMESTEP = 0;
	// CBS cbs;
	vector<std::list<std::pair<int, int>>::iterator> agent_timesteps;
	vector<list<std::pair<int, int>>> paths;
	vector<std::pair<int, Action>> past_locs;
	std::unordered_map<int,int> vertex_occupied;
};

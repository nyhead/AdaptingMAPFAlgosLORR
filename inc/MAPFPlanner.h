#pragma once
#include <ctime>
#include "SharedEnv.h"
#include "ActionModel.h"
#include "CBS.h"
#include "ADG.h"
#undef MAX_TIMESTEP
class MAPFPlanner
{
public:
    SharedEnvironment* env;
	MAPFPlanner(SharedEnvironment* env): env(env){};
    MAPFPlanner(){env = new SharedEnvironment();};
	virtual ~MAPFPlanner() {delete env;};
	void getActions(vector<Action> & actions, std::shared_ptr<ADG_namespace::ADG> adg);

    virtual void initialize(int preprocess_time_limit);

    // return next states for all agents
    virtual void plan(int time_limit, std::vector<Action> & plan);
	void CBSplan(int limit, std::vector<Action> & actions);
	Action determineAction(std::pair<int,int> curr, std::pair<int,int> next, int curr_orientation);
	bool check = false;

	int CBS_TIMESTEP = 0;
	// CBS cbs;
	std::shared_ptr<ADG_namespace::ADG> adg;
	std::vector<std::list<std::pair<int, int>>::iterator> agent_timesteps;
	std::vector<list<std::pair<int, int>>> paths;
	std::vector<std::pair<int, Action>> past_locs;
	std::unordered_map<int,int> vertex_occupied;
};

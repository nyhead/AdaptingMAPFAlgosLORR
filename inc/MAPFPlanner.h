#pragma once
#include <ctime>
#include "SharedEnv.h"
#include "ActionModel.h"
#include "ECBS.h"
#include <lacam.hpp>
#include "ADG.h"
#include "lns2_LNS.h"
#include "lns2_AnytimeBCBS.h"
#include "lns2_AnytimeEECBS.h"
#include "lns2_pibt.h"
#include <mutex>
#include <queue>
#include <thread>
#include <functional>
#include <boost/tokenizer.hpp>
#include <string>
#include <future>

class MAPFPlanner
{
public:
    SharedEnvironment* env;
	MAPFPlanner(SharedEnvironment* env): env(env){

	};
    MAPFPlanner(){env = new SharedEnvironment();};
	virtual ~MAPFPlanner() {delete env;};

    virtual void initialize(int preprocess_time_limit);

    // return next states for all agents
    virtual void plan(int time_limit, std::vector<Action> & plan);
	void readParameters(std::string file = "parameters.txt");
	std::vector<std::list<std::pair<int,int>>> LNS2Plan(int limit, std::vector<int> start_locations, std::vector<int> goal_locations);
	void findStartGoalLocations(std::vector<int>& start_locations, std::vector<int>& goal_locations);
	std::vector<std::list<std::pair<int,int>>> LACAMplan(int limit, std::vector<int> start_locations, std::vector<int> goal_locations);
	std::vector<std::list<std::pair<int,int>>> ECBSplan(int limit, std::vector<int> start_locations, std::vector<int> goal_locations);
	// void fillInstance()
	Action determineAction(std::pair<int,int> curr, std::pair<int,int> next, int curr_orientation);
	int determineOrientation(int y, int x);
	std::pair<int, int> lineariseCoords(int coord) const {
		return {coord / env->cols, coord % env->cols};
	}
	void getActions(vector<Action>& actions);
	bool validateCompletion(Action action, std::shared_ptr<ADG_namespace::Node> node, int agent_id);
	int get_x (int k) { return k % env->cols; };
	int get_y (int k) { return k / env->cols; };
	bool checkAllAgentsSameAdg();

	void addPlan(int limit);
	bool check = false;
	int planning_time_sum = 0;
	int planning_runs = 0;
	// CBS cbs;
	int instance_num_agents = 0;
	// std::shared_ptr<ADG_namespace::ADG> adg = nullptr;
	// std::shared_ptr<std::vector<std::shared_ptr<ADG_namespace::Node>>> commit_cut_ptr = nullptr;

	vector<std::list<std::pair<int, int>>::iterator> agent_timesteps;
	vector<list<std::pair<int, int>>> paths;
	vector<std::pair<int, Action>> past_locs;
	std::unordered_map<int,int> vertex_occupied;
	std::mutex queue_mutex;
	std::thread planner_thread;
	std::unique_ptr<ADG_namespace::ADG> adg;
	std::shared_ptr<LACAM_PREFIX_Instance> ins;
	std::function<std::vector<std::list<std::pair<int,int>>>(int, std::vector<int> start_locations, std::vector<int> goal_locations)> planner;
	std::future<std::vector<std::list<std::pair<int,int>>>> planner_future;
	bool cmm_ct_active = false;
	std::vector<int> agent_adg_index;
	bool replan_needed = false;
	
};
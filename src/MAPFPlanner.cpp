#include <random>
#include <Entry.h>

//default planner includes
#include "planner.h"
#include "const.h"
#include "CBS.h"
#include <boost/log/trivial.hpp>
void MAPFPlanner::initialize(int preprocess_time_limit)
{
    ///////////////////////////////////////////////////////////////////////////
	/// load the instance
    //////////////////////////////////////////////////////////////////////
	// Instance instance(vm["map"].as<string>(), vm["agents"].as<string>(),
	// 	vm["agentNum"].as<int>(), vm["agentIdx"].as<string>(),
	// 	vm["rows"].as<int>(), vm["cols"].as<int>(), vm["obs"].as<int>(), vm["warehouseWidth"].as<int>());
 // Instance instance;
	// // std::cout<<"step 1";
 // instance.my_map = env->map;
 // instance.num_of_agents = env->num_of_agents;
 // for (int i = 0; i < env->num_of_agents; i++) {
 // 	// std::cout <<  env->curr_states[i].location;
 //     instance.start_locations.push_back(env->curr_states.at(i).location);
 //     instance.goal_locations.push_back(env->goal_locations[i].front().first);
 // }
	// // srand(vm["seed"].as<int>());
 //
	int runs = 1;


	//////////////////////////////////////////////////////////////////////
	/// initialize the solver
    //////////////////////////////////////////////////////////////////////
	// CBS cbs(instance, false, 0);
	// cbs.setPrioritizeConflicts(true);
	// cbs.setDisjointSplitting(true);
	// cbs.setBypass(true);
	// cbs.setRectangleReasoning(rectangle_strategy::GR);
	// cbs.setCorridorReasoning(corridor_strategy::GC);
	// cbs.setHeuristicType(heuristics_type::WDG);
	// cbs.setTargetReasoning(true);
	// cbs.setMutexReasoning(false);
	// cbs.setSavingStats(true);
	// cbs.setNodeLimit(MAX_NODES);
	//////////////////////////////////////////////////////////////////////
	/// run
	//////////////////////////////////////////////////////////////////////
	// double runtime = 0;
	// int min_f_val = 0;
	// for (int i = 0; i < runs; i++)
	// {
	// 	cbs.clear();
	// 	cbs.solve(60, min_f_val);
	// 	runtime += cbs.runtime;
	// 	if (cbs.solution_found)
	// 		break;
	// 	min_f_val = (int) cbs.min_f_val;
	// 	cbs.randomRoot = true;
	// }
	// cbs.runtime = runtime;

	//////////////////////////////////////////////////////////////////////
	/// write results to files
	//////////////////////////////////////////////////////////////////////

	// if (cbs.solution_found)
	// cbs.savePaths("paths.txt");
	// cbs.clearSearchEngines();

    // use the remaining entry time limit (after task scheduling) for path planning, -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int limit = preprocess_time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::initialize(limit, env);
    return;
}


// plan using simple A* that ignores the time dimension
void MAPFPlanner::plan(int time_limit,vector<Action> & actions) 
{
    // use the remaining time after task schedule for path planning, -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int limit = time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;

    DefaultPlanner::plan(limit, actions, env);
    return;
}

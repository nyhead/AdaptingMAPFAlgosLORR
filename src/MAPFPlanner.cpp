#include <random>
#include <Entry.h>

//default planner includes
#include "planner.h"
#include "const.h"

#include <boost/log/trivial.hpp>
void MAPFPlanner::initialize(int preprocess_time_limit)
{
    ///////////////////////////////////////////////////////////////////////////
	/// load the instance
    //////////////////////////////////////////////////////////////////////

    // use the remaining entry time limit (after task scheduling) for path planning, -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int limit = preprocess_time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    // DefaultPlanner::initialize(limit, env);
    return;
}


// plan using simple A* that ignores the time dimension
void MAPFPlanner::plan(int time_limit,vector<Action> & actions) 
{
    // use the remaining time after task schedule for path planning, -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int limit = time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
	if (!check)
	{
		std::cout<< "PLANNING START" << std::endl;
		Instance instance;
		// std::cout<<"step 1";
		instance.my_map = env->map;
		instance.num_of_cols = 32;
		instance.num_of_rows = 32;
		instance.map_size = instance.num_of_cols*instance.num_of_rows;
		instance.num_of_agents = env->num_of_agents;
		for (int i = 0; i < env->num_of_agents; i++) {
			// std::cout <<  env->curr_states[i].location;
			instance.start_locations.push_back(env->curr_states.at(i).location);
			instance.goal_locations.push_back(env->goal_locations[i].front().first);
		}

		int runs = 1;
		std::cout << "1" << std::endl;

		//////////////////////////////////////////////////////////////////////
		/// initialize the solver
		//////////////////////////////////////////////////////////////////////
		std::cout << "2" << std::endl;
		CBS cbs(instance, true, 1);
		cbs.setPrioritizeConflicts(true);
		cbs.setDisjointSplitting(true);
		cbs.setBypass(true);
		cbs.setRectangleReasoning(rectangle_strategy::GR);
		cbs.setCorridorReasoning(corridor_strategy::GC);
		cbs.setHeuristicType(heuristics_type::WDG);
		cbs.setTargetReasoning(true);
		cbs.setMutexReasoning(false);
		cbs.setSavingStats(true);
		cbs.setNodeLimit(MAX_NODES);


		//////////////////////////////////////////////////////////////////////
		/// run
		//////////////////////////////////////////////////////////////////////

		double runtime = 0;
		int min_f_val = 0;
		for (int i = 0; i < runs; i++)
		{
			cbs.clear();
			cbs.solve(limit, min_f_val);
			runtime += cbs.runtime;
			if (cbs.solution_found)
				break;
			min_f_val = (int) cbs.min_f_val;
			cbs.randomRoot = true;
		}
		cbs.runtime = runtime;

		//////////////////////////////////////////////////////////////////////
		/// write results to files
		//////////////////////////////////////////////////////////////////////

		if (cbs.solution_found)
		{
			cbs.savePaths("paths.txt");
			// paths = cbs.paths;
			// search_engines = cbs.search_engines;
		}
		// getActions(actions);
		check = true;
	}

	// actions = vector<Action>(env->curr_states.size(), Action::FW);
    // DefaultPlanner::plan(limit, actions, env);
    return;
}

void MAPFPlanner::getActions(vector<Action> & actions)
{

	actions = vector<Action>(env->curr_states.size(), Action::FW);
	for (int i = 0; i <env->num_of_agents; i++)
	{

		if (CBS_TIMESTEP + 1  < paths[i]->size())
		{

			auto t = paths[i]->at(CBS_TIMESTEP);
			auto tNext = paths[i]->at(CBS_TIMESTEP + 1);

			int ax = search_engines[0]->instance.getRowCoordinate(t.location);
			std::cout<< "getting actions" << CBS_TIMESTEP << std::endl;
			int ay = search_engines[0]->instance.getColCoordinate(t.location);

			int bx = search_engines[0]->instance.getRowCoordinate(tNext.location);
			int by = search_engines[0]->instance.getColCoordinate(tNext.location);

			int xdiff = bx - ax;
			int ydiff = by - ay;

			int orientation = 5;  // 0:east, 1:south, 2:west, 3:north
			std::cout<< "xdiff = " << xdiff << std::endl;
			if (xdiff == 1 && ydiff == 0)
			{
				orientation = 0;
			} else if (xdiff == 0 && ydiff == 1)
			{
				orientation = 1;
			} else if (xdiff == -1 && ydiff == 0)
			{
				orientation = 2;
			} else if (xdiff == 0 && ydiff == -1)
			{
				orientation = 3;
			}

			// Code taken from 8551repo
			int orientationDiff = orientation - env->curr_states[i].orientation;
			std::cout << "orientationDiff"  << orientationDiff << std::endl;
			if (orientationDiff == 0)
			{
				std::cout << "FW" << std::endl;
				actions[i] = Action::FW;
			}
			else if (orientationDiff == 1 || orientationDiff == -3)
			{
				std::cout << "CR" << std::endl;
				actions[i] = Action::CR; // Clockwise rotation
			}
			else if (orientationDiff == -1 || orientationDiff == 3)
			{
				std::cout << "CCR" << std::endl;
				actions[i] = Action::CCR; // Counter clockwise rotation
			}
			// Path cannot result in orientation diff of 2 since it would represent that as two 90-degree rotations
			// CBS_TIMESTEP++;

		}
	}
}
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
	// DefaultPlanner::plan(limit, actions, env);
	MAPFPlanner::CBSplan(limit, actions);
    return;
}
void MAPFPlanner::CBSplan(int limit, std::vector<Action>& actions)
{
	if (!check)
	{
		// std::cout<< "PLANNING START" << std::endl;
		Instance instance;
		// std::cout<<"step 1";
		instance.my_map = env->map;
		instance.num_of_cols = env->cols;
		instance.num_of_rows = env->rows;
		instance.map_size = instance.num_of_cols*instance.num_of_rows;
		instance.num_of_agents = env->num_of_agents;
		for (int i = 0; i < env->num_of_agents; i++) {
			// std::cout <<  env->curr_states[i].location;
			instance.start_locations.push_back(env->curr_states.at(i).location);
			instance.goal_locations.push_back(env->goal_locations[i].front().first);
		}

		int runs = 1;
		// std::cout << "1" << std::endl;

		//////////////////////////////////////////////////////////////////////
		/// initialize the solver
		//////////////////////////////////////////////////////////////////////
		// std::cout << "2" << std::endl;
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
			// std::cout<<"SOLUUTION FOUND" << std::endl;
			// std::cout<<"SOLUUTION FOUND" << std::endl;
			// std::cout<<"SOLUUTION FOUND" << std::endl;
			// std::cout<<"SOLUUTION FOUND" << std::endl;
			// std::cout<<"SOLUUTION FOUND" << std::endl;
			cbs.savePaths("paths.txt");
			paths = std::vector< std::list<std::pair<int,int>>>(env->num_of_agents);
			agent_timesteps = std::vector<std::list<std::pair<int, int>>::iterator>(env->num_of_agents);
			for (int i = 0; i < env->num_of_agents; i++) {
				for (int j = 0; j < cbs.paths[i]->size(); j++) {
					auto t = cbs.paths[i]->at(j);
					// std::cout << "getting actions" << std::endl;


					paths[i].emplace_back(
					t.location / env->rows,t.location - ((t.location / env->rows)*env->rows)
					);
					std::cout << "path " << t.location / env->rows << t.location - ((t.location / env->rows)*env->rows) << std::endl;
				}
				agent_timesteps[i] = paths[i].begin();
			}
			past_locs = std::vector< std::pair<int,Action> >(env->num_of_agents, std::pair<int,Action>(0,Action::W));
			cbs.clearSearchEngines();
		}


		check = true;
	}

	getActions(actions);
}

void MAPFPlanner::getActions(vector<Action> & actions)
{

	actions = vector<Action>(env->curr_states.size(), Action::W);
	for (int i = 0; i <env->num_of_agents; i++)
	{

		std::cout << "current timestep: " << env->curr_timestep << std::endl;

		// if (past_locs[i].first == env->curr_states[i].location && past_locs[i].second == Action::FW)
		// {
		// 	actions[i] = Action::FW;
		// 	std::cout << "AGENT ORIENTATION WHEN FAILED" << env->curr_states[i].orientation << std::endl;
		// 	std::cout << "AGENT DID NOT MOVE DESPITE FORWARD ACTION AND CORRECT ORIENTATION" << std::endl;
		// 	continue;
		// }


		auto nextit = agent_timesteps[i];

		std::cout << "currentit" << agent_timesteps[i]->first*env->rows +agent_timesteps[i]->second << std::endl;
		std::cout << "end of path" << paths[i].end()->first << paths[i].end()->second << std::endl;
		std::advance(nextit,1);
		auto actual_end = paths[i].end();
		actual_end--;
		std::cout << "end of path" << actual_end->first << actual_end->second << std::endl;
		if (env->curr_states.at(i).location != env->goal_locations[i].front().first)
		{
			std::cout << "nextit" << nextit->first << " " << nextit->second << std::endl;
			std::cout << "goal location" << env->goal_locations[i].front().first << std::endl;

			std::cout << "agent " << env->curr_states.at(i).location << std::endl;
			int ay = agent_timesteps[i]->first;
			int ax = agent_timesteps[i]->second;

			int by = nextit->first;
			int bx = nextit->second;


			std::cout << "agent " << i << " lo_curr: " << ax << "," << ay << " " << env->map[env->curr_states.at(i).location] << std::endl;
			std::cout << "agent " << i << " lo_next: " << bx << "," << by << " " << env->map[by*32 + bx]  << std::endl;

			int xdiff = bx - ax;
			int ydiff = by - ay;
			int orientation = 5;  // 0:east, 1:south, 2:west, 3:north
			std::cout<< "xdiff = " << xdiff << std::endl;
			std::cout<< "agent orientation" << env->curr_states[i].orientation << std::endl;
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
			int orientationDiff = orientation - env->curr_states[i].orientation;
			int target_location = by * env->rows + bx;
			std::cout << "orientationDiff"  << orientationDiff << std::endl;
			if (orientationDiff == 0)
			{
				std::cout << "FW" << std::endl;
				// if (vertex_occupied.count(target_location) == 1)
				// {
				// 	actions[i] = Action::W;
				// 	target_location = ay * env->rows + ax;

				// } else
				// {
				// 	actions[i] = Action::FW;
				// 	vertex_occupied.erase(env->curr_states[i].location);
				// 	agent_timesteps[i] = nextit;
				// }
				actions[i] = Action::FW;
				// vertex_occupied.erase(env->curr_states[i].location);
				agent_timesteps[i] = nextit;

			}
			else if (orientationDiff == 1 || orientationDiff == -3)
			{
				std::cout << "CR" << std::endl;
				actions[i] = Action::CR; // Clockwise rotation
				target_location =env->curr_states[i].location;
			}
			else if (orientationDiff == -1 || orientationDiff == 3)
			{
				std::cout << "CCR" << std::endl;
				actions[i] = Action::CCR; // Counter clockwise rotation
				target_location = env->curr_states[i].location;
			} else {
				std::cout << "TWICE CCR" << std::endl;
				actions[i] = Action::CCR; // Counter clockwise rotation
				target_location = env->curr_states[i].location;
				}

			vertex_occupied[target_location] = i;
			past_locs[i] = std::pair<int, Action>(env->curr_states.at(i).location, actions[i]);
			std::cout << endl;
		} else
		{
			check = false;
			past_locs.clear();
			paths.clear();
			agent_timesteps.clear();
			vertex_occupied.clear();
			// past_locs = std::vector< std::pair<int,Action> >(env->num_of_agents, std::pair<int,Action>(0,Action::W));
			// paths = std::vector< std::list<std::pair<int,int>>>(env->num_of_agents);
			// agent_timesteps = std::vector<std::list<std::pair<int, int>>::iterator>(env->num_of_agents);
		}

	}
}
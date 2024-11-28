#include <random>
#include <Entry.h>

//default planner includes
// #include "planner.h"
#include "const.h"
#include <unordered_map>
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
	MAPFPlanner::ECBSplan(limit, actions);
    return;
}

void MAPFPlanner::ECBSplan(int limit, std::vector<Action>& actions) {
	if (!check && !env->goal_locations.empty() && !env->curr_states.empty()) {
		

		high_level_solver_type s = high_level_solver_type::EES;

		EECBS_PREFIX_heuristics_type h = EECBS_PREFIX_heuristics_type::WDG;


		EECBS_PREFIX_heuristics_type h_hat = EECBS_PREFIX_heuristics_type::GLOBAL; // inadmissible heuristics


		conflict_selection conflict = conflict_selection::EARLIEST;
		node_selection n = node_selection::NODE_CONFLICTPAIRS;


		// srand((sint)time(0));

		///////////////////////////////////////////////////////////////////////////
		EECBS_PREFIX_Instance instance;
		// std::cout<<"step 1";

		instance.num_of_cols = env->cols;
		instance.num_of_rows = env->rows;
		instance.map_size = instance.num_of_cols*instance.num_of_rows;
		instance.my_map = env->map;
		// std::unordered_map<int,int> avoid_duplicate_goals;
		instance.num_of_agents = 0;
		std::unordered_map<int, int> goal_location_exists;
		for (int i = 0; i < env->num_of_agents; i++) {
			instance.num_of_agents++;
			instance.start_locations.push_back(env->curr_states.at(i).location);
			// std::cout << "agent " << i << " start: " << env->curr_states.at(i).location << " goal: " << env->goal_locations[i].front().first <<  std::endl;
			
			// if (env->goal_locations[i].size() == 0) break;
			if (env->goal_locations[i].size() == 0 || goal_location_exists.count(env->goal_locations[i].front().first) > 0) {
				instance.goal_locations.push_back(env->curr_states.at(i).location);
				continue;
			}
			instance.goal_locations.push_back(env->goal_locations[i].front().first);
			goal_location_exists[env->goal_locations[i].front().first] = 1;
			// if (avoid_duplicate_goals.count(env->goal_locations[i].front().first) == 0) {
			// 	avoid_duplicate_goals[env->goal_locations[i].front().first] = i;
			// }
			
		}
		instance_num_agents = instance.num_of_agents;
		// instance.num_of_agents = env->num_of_agents;
		int restart = 0;
		int runs = 1 + restart;
		//////////////////////////////////////////////////////////////////////
		// initialize the solver

		ECBS ecbs(instance, true, 2);
		// ecbs.num_of_agents = env->num_of_agents;
		ecbs.setPrioritizeConflicts(true);
		ecbs.setDisjointSplitting(true);
		ecbs.setBypass(true);
		ecbs.setRectangleReasoning(true);
		ecbs.setCorridorReasoning(true);
		ecbs.setHeuristicType(h, h_hat);
		ecbs.setTargetReasoning(true);
		ecbs.setMutexReasoning(false);
		ecbs.setConflictSelectionRule(conflict);
		ecbs.setNodeSelectionRule(n);
		ecbs.setSavingStats(false);
		ecbs.setHighLevelSolver(s, 1.2);
		//////////////////////////////////////////////////////////////////////
		// run
		double runtime = 0;
		int lowerbound = 0;
		int cutoffTime = 60;

		try
{		for (int i = 0; i < runs; i++)
		{
			ecbs.clear();
			ecbs.solve(cutoffTime / runs, lowerbound);
			runtime += ecbs.runtime;
			if (ecbs.solution_found) {
			paths = std::vector< std::list<std::pair<int,int>>>(instance.num_of_agents);
			agent_timesteps = std::vector<std::list<std::pair<int, int>>::iterator>(instance.num_of_agents);
			for (int i = 0; i < instance.num_of_agents; i++) {
				for (int j = 0; j < ecbs.paths[i]->size(); j++) {
					auto t = ecbs.paths[i]->at(j);
					// std::cout << "getting actions" << std::endl;


					paths[i].emplace_back(
					t.location / env->cols,t.location - ((t.location / env->cols)*env->cols)
					);
					// std::cout << "path " << t.location / env->rows << t.location - ((t.location / env->rows)*env->rows) << std::endl;
				}
				agent_timesteps[i] = paths[i].begin();
			}				
				break;
			}
			lowerbound = ecbs.getLowerBound();
			ecbs.randomRoot = true;
			cout << "Failed to find solutions in Run " << i << endl;
		}
		ecbs.runtime = runtime;

		if (ecbs.solution_found) {
			ecbs.savePaths("paths.txt");
		}
			

		ecbs.clearSearchEngines();
		adg = std::make_shared<ADG_namespace::ADG>(paths);
		check = true;
		adg->print();}
			catch(const std::exception& e){
			std::cout<<"this is causing issues" << std::endl;
		}
	}
	try{

	getActions(actions, adg);
	}	catch(const std::exception& e){
			std::cout<<"this is causing issues" << std::endl;
		}

}

void MAPFPlanner::getActions(vector<Action>& actions, std::shared_ptr<ADG_namespace::ADG> adg)
{
    actions = vector<Action>(env->curr_states.size(), Action::NA);
	std::cout << "num of agents:" << env->num_of_agents<<std::endl;
	int num_finished = 0;
    for (int i = 0; i < instance_num_agents; i++)
    {
        if (adg->past_locs[i] >= (*adg)[i].size()) {
			num_finished++;
            continue;
        }
		if (lineariseCoords(env->curr_states[i].location) != (*adg)[i][adg->past_locs[i]]->start) {
			adg->past_locs[i]--;
			(*adg)[i][adg->past_locs[i]]->status = ADG_namespace::node_status::STAGED;
		}

        auto& plan = (*adg)[i];
        std::shared_ptr<ADG_namespace::Node> node = plan[adg->past_locs[i]];
        Action action = determineAction(node->start, node->goal, env->curr_states[i].orientation);


		// if (i == 8) {
		// 	const auto& t = env->curr_states[8]; 
		// 	std::pair<int,int> real_loc = std::make_pair(t.location / env->rows,t.location - ((t.location / env->rows)*env->rows));
		// 	std::cout << "Agent " << 8 << " real location" << real_loc.first << real_loc.second << " " << node->start.first << node->start.second << std::endl;
		// 	std::cout << "action: " << action << std::endl;
		// }
        bool waiting_for_dependencies = false;
        for (auto dependency : node->edges) {
            // std::cout << "Dependency ID: " << dependency->id 
            //         << " Status: " << static_cast<int>(dependency->status) 
            //         << " Start: (" << dependency->start.first << ", " << dependency->start.second << ")" 
            //         << " Goal: (" << dependency->goal.first << ", " << dependency->goal.second << ")"
            //         << std::endl;
            if (dependency->id != i && dependency->status != ADG_namespace::node_status::COMPLETED) {
                    action = Action::W;
                    waiting_for_dependencies = true;
                	break;
            }
        }

        //all dependencies are non-conflicting(non ongoing), and we can stay at the next location(which is current one)
        if (!waiting_for_dependencies) {
			node->status = ADG_namespace::node_status::ONGOING;
			if (validateAction(action, node, i)) {
 				node->status = ADG_namespace::node_status::COMPLETED;
			}
        }


        if (node->status == ADG_namespace::node_status::COMPLETED) {

            adg->past_locs[i]++;
        }


        actions[i] = action;
    }

	if (num_finished == instance_num_agents) {
		check = false;
		adg->clear();
	}
}
bool MAPFPlanner::validateAction(Action action, std::shared_ptr<ADG_namespace::Node> node, int agent_id) {
	const auto& t = env->curr_states[agent_id]; 
	std::pair<int,int> real_loc = std::make_pair(t.location / env->cols,t.location - ((t.location / env->cols)*env->cols));
	if (real_loc != node->start) {
		// std::cout << "Agent " << agent_id << " real location" << real_loc.first << real_loc.second << " " << node->start.first << node->start.second << std::endl;
		// std::cout << "Agent " << agent_id << " real location doesn't match" << std::endl;
		return false;
	}

	if (node->start == node->goal && action == Action::W) return true;

	int orientation = determineOrientation(node->goal.first -  real_loc.first, node->goal.second -  real_loc.second);

	if (node->start != node->goal && action == Action::FW && t.orientation == orientation) return true;

	return false;
}
int MAPFPlanner::determineOrientation(int ydiff, int xdiff) {
	int orientation = 0;
	if (xdiff == 1 && ydiff == 0)
	{
		orientation = 0;
	}
	else if (xdiff == 0 && ydiff == 1)
	{
		orientation = 1;
	}
	else if (xdiff == -1 && ydiff == 0)
	{
		orientation = 2;
	}
	else if (xdiff == 0 && ydiff == -1)
	{
		orientation = 3;
	}
	return orientation;
}
Action MAPFPlanner::determineAction(std::pair<int,int> curr, std::pair<int,int> next, int curr_orientation) {
	Action action = Action::W;

	if (curr == next) return action;

	int ay = curr.first;
	int ax = curr.second;

	int by = next.first;
	int bx = next.second;

	// BOOST_LOG_TRIVIAL(debug) << "Agent " << i << " current location: (" << ax << ", " << ay << "), "
	//                             << env->map[env->curr_states.at(i).location];
	// BOOST_LOG_TRIVIAL(debug) << "Agent " << i << " next location: (" << bx << ", " << by << "), "
	//                             << env->map[by * 32 + bx];

	int xdiff = bx - ax;
	int ydiff = by - ay;
	int orientation = 5; // 0:east, 1:south, 2:west, 3:north
	// BOOST_LOG_TRIVIAL(debug) << "xdiff = " << xdiff;
	// BOOST_LOG_TRIVIAL(debug) << "Agent orientation: " << env->curr_states[i].orientation;

	 orientation = determineOrientation(ydiff, xdiff);
	int orientationDiff = orientation - curr_orientation;
	// int target_location = by * env->rows + bx;
	// BOOST_LOG_TRIVIAL(debug) << "Orientation difference: " << orientationDiff;

	if (orientationDiff == 0)
	{
		// BOOST_LOG_TRIVIAL(debug) << "Action: Move Forward";
		action = Action::FW;
	}
	else if (orientationDiff == 1 || orientationDiff == -3)
	{
		// BOOST_LOG_TRIVIAL(debug) << "Action: Rotate Clockwise";
		action = Action::CR; // Clockwise rotation
	}
	else if (orientationDiff == -1 || orientationDiff == 3)
	{
		// BOOST_LOG_TRIVIAL(debug) << "Action: Rotate Counter-Clockwise";
		action = Action::CCR; // Counter-clockwise rotation
	}
	else
	{
		// BOOST_LOG_TRIVIAL(debug) << "Action: Rotate Counter-Clockwise Twice";
		action = Action::CCR; // Counter-clockwise rotation
	}


	return action;
}
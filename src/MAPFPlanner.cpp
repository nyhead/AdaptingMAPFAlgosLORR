#include <random>
#include <Entry.h>

// Default planner includes
#include "planner.h"
#include "const.h"

#include <boost/log/core.hpp>
#include <boost/log/trivial.hpp>
#include <boost/log/expressions.hpp>

#include <string>

void MAPFPlanner::initialize(int preprocess_time_limit)
{
    ///////////////////////////////////////////////////////////////////////////
    /// Load the instance
    ///////////////////////////////////////////////////////////////////////////

    // Use the remaining entry time limit (after task scheduling) for path planning,
    // -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int limit = preprocess_time_limit -
                std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() -
                DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    // DefaultPlanner::initialize(limit, env);
	    boost::log::core::get()->set_filter(
        boost::log::trivial::severity >= boost::log::trivial::info
    );
    return;
}
std::string convert_pair_string(const std::pair<int,int>& loc ) {
    std::string out = '(' + std::to_string(loc.first) + ','  + std::to_string(loc.second) + ')';
    return out;
}

std::string linearise_coords(int coords, int rows) {
    std::string coords_linear_str = '(' + std::to_string(coords/rows) + ','  + std::to_string(coords - (coords/rows)*rows)+ ')';
    return coords_linear_str;
}



// Plan using simple A* that ignores the time dimension
void MAPFPlanner::plan(int time_limit, vector<Action>& actions)
{
    // Use the remaining time after task schedule for path planning,
    // -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int limit = time_limit -
                std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() -
                DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    // DefaultPlanner::plan(limit, actions, env);
    MAPFPlanner::CBSplan(limit, actions);
    return;
}

void MAPFPlanner::CBSplan(int limit, std::vector<Action>& actions)
{
    if (!check)
    {
        BOOST_LOG_TRIVIAL(debug) << "PLANNING START";
        Instance instance;
        // BOOST_LOG_TRIVIAL(debug) << "Step 1";
        instance.my_map = env->map;
        instance.num_of_cols = env->cols;
        instance.num_of_rows = env->rows;
        instance.map_size = instance.num_of_cols * instance.num_of_rows;
        instance.num_of_agents = env->num_of_agents;
        for (int i = 0; i < env->num_of_agents; i++) {
            // BOOST_LOG_TRIVIAL(debug) << env->curr_states[i].location;
            instance.start_locations.push_back(env->curr_states.at(i).location);
            instance.goal_locations.push_back(env->goal_locations[i].front().first);
        }

        int runs = 1;
        // BOOST_LOG_TRIVIAL(debug) << "1";

        //////////////////////////////////////////////////////////////////////
        /// Initialize the solver
        //////////////////////////////////////////////////////////////////////
        // BOOST_LOG_TRIVIAL(debug) << "2";
        CBS cbs(instance, true, 2);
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
        /// Run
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
            min_f_val = static_cast<int>(cbs.min_f_val);
            cbs.randomRoot = true;
        }
        cbs.runtime = runtime;

        //////////////////////////////////////////////////////////////////////
        /// Write results to files
        //////////////////////////////////////////////////////////////////////

        if (cbs.solution_found)
        {
            BOOST_LOG_TRIVIAL(info) << "SOLUTION FOUND";
            cbs.savePaths("paths.txt");
            paths = std::vector<std::list<std::pair<int, int>>>(env->num_of_agents);
            agent_timesteps = std::vector<std::list<std::pair<int, int>>::iterator>(env->num_of_agents);
            for (int i = 0; i < env->num_of_agents; i++) {
                for (size_t j = 0; j < cbs.paths[i]->size(); j++) {
                    auto t = cbs.paths[i]->at(j);
                    // BOOST_LOG_TRIVIAL(debug) << "Getting actions";

                    paths[i].emplace_back(
                        t.location / env->rows,
                        t.location - ((t.location / env->rows) * env->rows)
                    );
                    BOOST_LOG_TRIVIAL(debug) << "Path " << t.location / env->rows << ", " << t.location - ((t.location / env->rows) * env->rows);
                }
                agent_timesteps[i] = paths[i].begin();
            }
            past_locs = std::vector<std::pair<int, Action>>(env->num_of_agents, std::make_pair(0, Action::W));
            cbs.clearSearchEngines();
        }
        // ADG_namespace::ADG adg(paths);
        // adg_p = &adg;
        // adg.print();
        adg = std::make_shared<ADG_namespace::ADG>(paths);
        check = true;
        // adg->print();
    }

    getActions(actions, adg);
}

void MAPFPlanner::getActions(vector<Action>& actions, std::shared_ptr<ADG_namespace::ADG> adg)
{
    actions = vector<Action>(env->curr_states.size(), Action::W);
    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (adg->past_locs[i] >= (*adg)[i].size()) {
            // check = false;
            // adg.reset();
            // return;

            continue;
        }


        auto& plan = (*adg)[i];
        std::shared_ptr<ADG_namespace::Node> node = plan[adg->past_locs[i]];
        // if (node->status == ADG_namespace::node_status::COMPLETED) std::cout << "already complete" <<std::endl;

        node->status = ADG_namespace::node_status::ONGOING;
        Action action = determineAction(node->start, node->goal, env->curr_states[i].orientation);
        bool waiting_for_dependencies = false;
        for (auto dependency : node->edges) {
            std::cout << "Dependency ID: " << dependency->id 
                    << " Status: " << static_cast<int>(dependency->status) 
                    << " Start: (" << dependency->start.first << ", " << dependency->start.second << ")" 
                    << " Goal: (" << dependency->goal.first << ", " << dependency->goal.second << ")"
                    << std::endl;
            if (dependency->id != i && dependency->status != ADG_namespace::node_status::COMPLETED) {
                if (dependency->timestep == node->timestep+1 || dependency->timestep == node->timestep) {
                    action = action == Action::FW ? Action::W : action;
                    waiting_for_dependencies = true;
                }
                // std::cout << "\nhappened at a real timestep " << env->curr_timestep << std::endl;
                // std::cout << "agent " << i << " " << adg->past_locs[i] << "th node " << node->start.first << "," << node->start.second << action << " at timestep " << node->timestep;
                // std::cout << "\tthere is a dependency that is ongoing of agent " << dependency->id  << " "<< dependency->start.first << "," << dependency->start.second << action << " at timestep " << dependency->timestep << std::endl;
                break;
            }
        }

        //all dependencies are non-conflicting(non ongoing), and we can stay at the next location(which is current one)
        if (!waiting_for_dependencies) {
            if (node->start == node->goal && action == Action::W) {
                node->status = ADG_namespace::node_status::COMPLETED;
            }
            //all dependencies are non-conflicting(non ongoing), and we can move to the next location 
            else if (node->start != node->goal && action == Action::FW) {
                node->status = ADG_namespace::node_status::COMPLETED;
            }
        }

        // if ((adg->past_locs[i] + 1) == (*adg)[i].size()) {node->status = ADG_namespace::node_status::COMPLETED;}

        if (node->status == ADG_namespace::node_status::COMPLETED) {
            // if (adg->past_locs[i] < (*adg)[i].size()) {
            // }
            adg->past_locs[i]++;
        }

        // if (env->curr_timestep == node->timestep) {
        //     std::cout << "Agent id: " << i << std::endl;
        //     std::cout << "Agent real location: " << linearise_coords(env->curr_states[i].location, env->rows) << "real orient: " << env->curr_states[i].orientation  << std::endl;
        //     std::cout << "Agent path location: " << convert_pair_string(plan[adg->past_locs[i]]->start) << " goal: " <<  convert_pair_string(plan[adg->past_locs[i]]->goal) << std::endl;
        //     std::cout << "Agent action: " << action << std::endl;



        //     std::cout << std::endl;
        // }
        actions[i] = action;
    }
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
    int orientationDiff = orientation - curr_orientation;
    // int target_location = by * env->rows + bx;
    BOOST_LOG_TRIVIAL(debug) << "Orientation difference: " << orientationDiff;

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
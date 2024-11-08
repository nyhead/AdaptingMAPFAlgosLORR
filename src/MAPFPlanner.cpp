#include <random>
#include <Entry.h>

// Default planner includes
#include "planner.h"
#include "const.h"

#include <boost/log/core.hpp>
#include <boost/log/trivial.hpp>
#include <boost/log/expressions.hpp>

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

        check = true;
    }

    getActions(actions);
}

void MAPFPlanner::getActions(vector<Action>& actions)
{
    actions = vector<Action>(env->curr_states.size(), Action::W);
    for (int i = 0; i < env->num_of_agents; i++)
    {
        BOOST_LOG_TRIVIAL(debug) << "Current timestep: " << env->curr_timestep;

        // If the agent didn't move despite a forward action and correct orientation
        // if (past_locs[i].first == env->curr_states[i].location && past_locs[i].second == Action::FW)
        // {
        //     actions[i] = Action::FW;
        //     BOOST_LOG_TRIVIAL(warning) << "Agent orientation when failed: " << env->curr_states[i].orientation;
        //     BOOST_LOG_TRIVIAL(warning) << "Agent did not move despite forward action and correct orientation";
        //     continue;
        // }

        auto nextit = agent_timesteps[i];

        BOOST_LOG_TRIVIAL(debug) << "Current location index: " << agent_timesteps[i]->first * env->rows + agent_timesteps[i]->second;
        BOOST_LOG_TRIVIAL(debug) << "End of path: " << paths[i].end()->first << ", " << paths[i].end()->second;

        auto actual_end = paths[i].end();
        actual_end--;
        BOOST_LOG_TRIVIAL(debug) << "Actual end of path: " << actual_end->first << ", " << actual_end->second;

        if (env->curr_states.at(i).location != env->goal_locations[i].front().first)
        {
            BOOST_LOG_TRIVIAL(debug) << "Next location: " << nextit->first << ", " << nextit->second;
            BOOST_LOG_TRIVIAL(debug) << "Goal location: " << env->goal_locations[i].front().first;

            BOOST_LOG_TRIVIAL(debug) << "Agent current location: " << env->curr_states.at(i).location;
            int ay = agent_timesteps[i]->first;
            int ax = agent_timesteps[i]->second;

            int by = nextit->first;
            int bx = nextit->second;

            BOOST_LOG_TRIVIAL(debug) << "Agent " << i << " current location: (" << ax << ", " << ay << "), "
                                     << env->map[env->curr_states.at(i).location];
            BOOST_LOG_TRIVIAL(debug) << "Agent " << i << " next location: (" << bx << ", " << by << "), "
                                     << env->map[by * 32 + bx];

            int xdiff = bx - ax;
            int ydiff = by - ay;
            int orientation = 5; // 0:east, 1:south, 2:west, 3:north
            BOOST_LOG_TRIVIAL(debug) << "xdiff = " << xdiff;
            BOOST_LOG_TRIVIAL(debug) << "Agent orientation: " << env->curr_states[i].orientation;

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
            int orientationDiff = orientation - env->curr_states[i].orientation;
            int target_location = by * env->rows + bx;
            BOOST_LOG_TRIVIAL(debug) << "Orientation difference: " << orientationDiff;

            if (orientationDiff == 0)
            {
                BOOST_LOG_TRIVIAL(debug) << "Action: Move Forward";
                actions[i] = Action::FW;
                agent_timesteps[i] = nextit;
            }
            else if (orientationDiff == 1 || orientationDiff == -3)
            {
                BOOST_LOG_TRIVIAL(debug) << "Action: Rotate Clockwise";
                actions[i] = Action::CR; // Clockwise rotation
                target_location = env->curr_states[i].location;
            }
            else if (orientationDiff == -1 || orientationDiff == 3)
            {
                BOOST_LOG_TRIVIAL(debug) << "Action: Rotate Counter-Clockwise";
                actions[i] = Action::CCR; // Counter-clockwise rotation
                target_location = env->curr_states[i].location;
            }
            else
            {
                BOOST_LOG_TRIVIAL(debug) << "Action: Rotate Counter-Clockwise Twice";
                actions[i] = Action::CCR; // Counter-clockwise rotation
                target_location = env->curr_states[i].location;
            }

            vertex_occupied[target_location] = i;
            past_locs[i] = std::make_pair(env->curr_states.at(i).location, actions[i]);
            BOOST_LOG_TRIVIAL(debug) << "";
        }
        else
        {
            check = false;
            past_locs.clear();
            paths.clear();
            agent_timesteps.clear();
            vertex_occupied.clear();
            // Resetting data structures for the next planning phase
        }
    }
}
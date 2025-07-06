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
	readParameters();
	return;
}


void MAPFPlanner::plan(int time_limit,vector<Action> & actions) 
{
    // if (adg)
        // std::cout << "Adg commit size on every timestep" << adg->commit_cut.size() << std::endl;
    // use the remaining time after task schedule for path planning, -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int limit = time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
	if (!adg) {
		adg.reset();
        std::vector<int> start_locations, goal_locations;
        findStartGoalLocations(start_locations, goal_locations);
        vector<list<pair<int,int>>> paths = planner(limit, start_locations, goal_locations);
        adg = std::make_unique<ADG_namespace::ADG>(paths);
        adg->lookahead = env->lookahead;
	}


    getActions(actions);
    if (adg) {
        // adg->print();
        if (!adg->is_finished && !replan_needed && std::count(actions.begin(), actions.end(), Action::W) == actions.size()) {
            // std::cout << "being triggered " << std::endl;
            adg.reset();
            replan_needed = false;
            return;
        }
    }
    
    if (replan_needed && (!planner_future.valid() || planner_future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)) {
        adg->computeCommitCut();
        adg->pruneAfterCommitCut(); // prepare for joining the new plan
        
        std::vector<int> start_locations, goal_locations;
        findStartGoalLocations(start_locations, goal_locations);
            // // std::cout << "\nnumber of agents " << N << std::endl;
        // std::cout << "size of start locations " << start_locations.size() << std::endl;
        // std::cout << "size of goal locations " << goal_locations.size() << std::endl;
        planner_future = std::async(std::launch::async,planner, limit, start_locations, goal_locations);
        replan_needed = false;
    }
    
    if (!adg->commit_cut.empty() && planner_future.valid() && 
        (planner_future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready || 
        (planner_future.valid() && adg->is_finished))) 
    {
        // std::cout << "Planner finished" << std::endl;
        // std::cout << "Running planner " << env->solver << " map " << env->map_name << " num_agents " << env->num_of_agents << std::endl;
        // std::cout << "Adg commit size when planner is finished" << adg->commit_cut.size() << std::endl;
        try {
            auto newPaths = planner_future.get();
            adg->is_finished = false;
            
            if (!newPaths.empty()) {
                // std::cout << "new paths size " << newPaths.size() << std::endl;
                adg->adJoin(newPaths, true, env->curr_timestep);
                adg->removeFinishedNodes();
                adg->commit_cut.clear();
                adg->past_locs.assign(env->num_of_agents, 0);
            } else {
                // std::cout << "Planner returned empty paths" << std::endl;
                adg.reset();
            }
        }
        catch (const std::exception& e) {
            std::cerr << "Planner threw an exception: " << e.what() << std::endl;
            adg.reset();
            replan_needed = true;
        }
        catch (...) {
            std::cerr << "Planner crashed or threw unknown exception." << std::endl;
            adg.reset();
            replan_needed = true;
        }
    }


    return;
}

bool MAPFPlanner::checkAllAgentsSameAdg() {
	int last_k = agent_adg_index[0];
	for (int i = 0; i < env->num_of_agents; i++) {
		int k = agent_adg_index[i];
		
		if (last_k != k) return false;
		last_k = k;
	}
	return true;
}

int getSecondLocation(const SharedEnvironment* env, int agent_id) {
    int task_id = env->curr_task_schedule[agent_id];

    if (task_id == -1) return -1;

    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end()) return -1;

    const Task& task = it->second;
    if (task.idx_next_loc + 1 < static_cast<int>(task.locations.size()))
        return task.locations[task.idx_next_loc + 1];

    return -1;
}

void MAPFPlanner::findStartGoalLocations(std::vector<int>& start_locations, std::vector<int>& goal_locations) {
    std::unordered_map<int, int> goal_location_exists;
    

    auto findNewGoalLocation = [&](int start) -> int {
        int j_d = 0;
        // in eecbs, sipp might have paths coming through goals of other agents
        int multiplier = 1;
        int y = get_y(start), x = get_x(start); 
        int nstart = y * env->cols + x;
        int ny = y, nx = x;
        std::vector<std::pair<int, int>> dirs = { {0, 1}, {0, -1}, {1, 0}, {-1, 0}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1} };
        

        while (multiplier < 100) {
            int dy = dirs[j_d].first * multiplier, dx = dirs[j_d].second * multiplier; 
            ny = y + dy; nx = x + dx;
            nstart = ny * env->cols + nx;
            j_d = (j_d + 1) % dirs.size(); 
            if (j_d == 0) multiplier++;
            
            // Check bounds
            if (nx < 0 || nx >= env->cols || ny < 0 || ny >= env->rows)
                continue;
                
            // Check if location is valid:
            // 1. Not already used as a goal
            // 2. Not an obstacle
            // 3. Not currently occupied by another agent
            if (goal_location_exists.count(nstart) == 0 && 
                !env->map[nstart]) {
                
                // Additional check: ensure the location is not immediately adjacent to another goal
                // This helps prevent immediate target conflicts
                bool adjacent_to_goal = false;
                for (const auto& dir : dirs) {
                    int adj_y = ny + dir.first;
                    int adj_x = nx + dir.second;
                    
                    if (adj_x >= 0 && adj_x < env->cols && adj_y >= 0 && adj_y < env->rows) {
                        int adj_loc = adj_y * env->cols + adj_x;
                        if (goal_location_exists.count(adj_loc) > 0) {
                            adjacent_to_goal = true;
                            break;
                        }
                    }
                }
                
                if (!adjacent_to_goal) {
                    break;
                }
            }
        }
        
        // If we couldn't find a good location, fall back to the original one but
        // make sure it's at least not an obstacle
        if (multiplier >= 100) {
            // Find any valid non-obstacle location as a last resort
            for (int ty = 0; ty < env->rows; ty++) {
                for (int tx = 0; tx < env->cols; tx++) {
                    int test_loc = ty * env->cols + tx;
                    if (!env->map[test_loc] && goal_location_exists.count(test_loc) == 0) {
                        return test_loc;
                    }
                }
            }
        }
        
        return nstart;
    };

    

    if (!adg)
    {        
        // // std::cout<<"creating new  adg"  << std::endl;
        for (int i = 0; i < env->num_of_agents; i++) {
                int start = env->curr_states.at(i).location;
                start_locations.push_back(start);
                if (env->goal_locations[i].empty() || goal_location_exists.count(env->goal_locations[i].front().first) > 0) {
                    int newGoalLocation = findNewGoalLocation(start);
                    goal_locations.push_back(newGoalLocation);
                    goal_location_exists[newGoalLocation] = 1;
                    continue;
                }
                goal_locations.push_back(env->goal_locations[i].front().first);
                goal_location_exists[env->goal_locations[i].front().first] = 1;
        }
    }
    else {
        // // std::cout<<"creating a new plan from commit cut goals as a start"  << std::endl;
        auto& cmmt = adg->commit_cut;
        // // std::cout << "start of the commit cut node\tgoal of the commit cut node\n";
        // for (const auto& n_w: cmmt) {
        //     if (auto n = n_w.lock()) {
        //         // std::cout << n->start.first << "," << n->start.second << "\t" << n->goal.first << "," << n->goal.second << std::endl;
        //     }
        // }
        // adg->print();
               // Ensure commit_cut has the right size
        // if (cmmt.size() != env->num_of_agents) {
        //     // std::cout << "Warning: commit_cut size (" << cmmt.size() 
        //               << ") doesn't match num_of_agents (" << env->num_of_agents << ")" << std::endl;
        //     cmmt.resize(env->num_of_agents);
        // }
        
        for (int i = 0; i < env->num_of_agents; i++) {
            if (i >= cmmt.size()) {
                // std::cout << "Error: commit_cut index " << i << " out of range (size: " << cmmt.size() << ")" << std::endl;
                // Fallback to current state
                int start = env->curr_states.at(i).location;
                start_locations.push_back(start);
                int goal = env->goal_locations[i].empty() ? start : env->goal_locations[i].front().first;
                goal_locations.push_back(goal);
                goal_location_exists[goal] = 1;
                continue;
            }
            
            // Check if the weak_ptr can be locked
            auto node_ptr = cmmt[i].lock();
            if (!node_ptr) {
                // std::cout << "Error: weak_ptr at index " << i << " is expired or null" << std::endl;
                // Fallback to current state
                int start = env->curr_states.at(i).location;
                start_locations.push_back(start);
                int goal = env->goal_locations[i].empty() ? start : env->goal_locations[i].front().first;
                goal_locations.push_back(goal);
                goal_location_exists[goal] = 1;
                continue;
            }

            // // std::cout << "Last goal of agent " << i << "\t" << (*adg)[i].back()->goal.first << (*adg)[i].back()->goal.second << std::endl;
            auto [start_y, start_x] = node_ptr->goal;
            int start = start_y * env->cols + start_x;
            start_locations.push_back(start);
            int goal =  env->goal_locations[i].size() > 0 ?  env->goal_locations[i].front().first : -1;
            if (start == goal) {
                int t = getSecondLocation(env, i);
                goal = t != -1 ? t : goal;
            }
            // Check if goal is valid
            if (goal == -1 || goal > env->rows*env->cols || env->map[goal] || env->goal_locations[i].empty() || goal_location_exists.count(goal) > 0) {
                int newGoalLocation = findNewGoalLocation(start);

                goal_locations.push_back(newGoalLocation);
                goal_location_exists[newGoalLocation] = 1;
                continue;
            }
            goal_locations.push_back(goal);
            goal_location_exists[goal] = 1;
        }
    }
}
std::vector<std::list<std::pair<int,int>>> MAPFPlanner::LNS2Plan(int limit, std::vector<int> start_locations, std::vector<int> goal_locations)
{
    // std::cout << "LNS PLAN" << std::endl;
    // Set default values for all parameters.
    // Input files and instance parameters.
    string mapFile = "default_map.txt";         // input file for map
    string agentsFile = "default_agents.txt";     // input file for agents
    int agentNum = 0;                             // number of agents

    // Output file names.
    string outputFile = "result";                 // output file name (no extension)
    string outputPathsFile = "paths.txt";         // output file for paths
    string statsFile = "stats.txt";               // output stats file

    // General experiment parameters.
    double cutoffTime = 6000;                   // cutoff time in seconds
    int screen = 1;                               // screen option (0: none; 1: LNS results; etc.)
    int seed = env->seed;                                 // random seed (0 by default)

    // Solver selection and options.
    string solverType = "LNS";                    // choose among "LNS", "A-BCBS", "A-EECBS"
    bool sipp = true;                             // use SIPP as the single-agent solver

    // Parameters for LNS.
    bool initLNS = true;                          // use LNS for initial solutions if needed
    int neighborSize = 8;                         // size of the neighborhood
    int maxIterations = 1;                        // maximum number of iterations
    string initAlgo = "PP";                       // initial MAPF algorithm ("EECBS", "PP", etc.)
    string replanAlgo = "PP";                     // replanning MAPF algorithm ("EECBS", "CBS", "PP")
    string destoryStrategy = "Adaptive";          // heuristics for finding subgroups
    string initDestoryStrategy = "Adaptive";      // heuristics for initial subgroup finding

    // Parameters for PIBT.
    int pibtWindow = 5;                           // window size for winPIBT
    bool winPibtSoftmode = true;                  // winPIBT soft mode

    // Set up the PIBT options.
    PIBTPPS_option pipp_option;
    pipp_option.windowSize = pibtWindow;
    pipp_option.winPIBTSoft = winPibtSoftmode;

    // Seed the random number generator.
    srand(seed);

    // Create the instance from the map and agents files.
    // Instance instance(mapFile, agentsFile, agentNum);
	LNS2_PREFIX_Instance instance;
	
	instance.my_map = env->map;
	instance.num_of_cols = env->cols;
	instance.num_of_rows = env->rows;
	instance.map_size = instance.num_of_cols*instance.num_of_rows;
	instance.num_of_agents = env->num_of_agents;

	// findStartGoalLocations(instance.start_locations, instance.goal_locations);
    instance.start_locations = start_locations;
    instance.goal_locations = goal_locations;
    // Choose and run the solver based on the default selection.
    std::vector<std::list<std::pair<int,int>>> paths(env->num_of_agents);
    bool succ = false;
    
    if (solverType == "LNS")
    {
        LNS2_PREFIX_LNS lns(instance, cutoffTime,
                initAlgo,
                replanAlgo,
                destoryStrategy,
                neighborSize,
                maxIterations,
                initLNS,
                initDestoryStrategy,
                sipp,
                screen,
                pipp_option);
        succ = lns.run();
        if (succ)
        {
			for (const auto &agent : lns.agents)
			{
				for (const auto &state : agent.path)
					paths.at(agent.id).emplace_back(instance.getRowCoordinate(state.location),instance.getColCoordinate(state.location));
			}

			check = true;
            lns.validateSolution();
        }

    }
    else if (solverType == "A-BCBS")  // Anytime BCBS (w, 1)
    {
        LNS2_PREFIX_AnytimeBCBS bcbs(instance, cutoffTime, screen);
        bcbs.run();
        bcbs.validateSolution();
        bcbs.writeResultToFile(outputFile + ".csv");
        bcbs.writeIterStatsToFile(statsFile);

		for (int i = 0; i < instance.num_of_agents; i++) {
			for (int j = 0; j < bcbs.solution[i].size(); j++) {
				auto t = bcbs.solution[i].at(j);
				paths.at(i).emplace_back(instance.getRowCoordinate(t.location),instance.getColCoordinate(t.location));
			}
		}					

    }
    else if (solverType == "A-EECBS")  // Anytime EECBS
    {
        LNS2_PREFIX_AnytimeEECBS eecbs(instance, cutoffTime, screen);
        eecbs.run();
        eecbs.validateSolution();

		for (int i = 0; i < instance.num_of_agents; i++) {
			for (int j = 0; j < eecbs.solution[i].size(); j++) {
				auto t = eecbs.solution[i].at(j);
				paths.at(i).emplace_back(instance.getRowCoordinate(t.location),instance.getColCoordinate(t.location));
			}
		}					

		check = true;	
        eecbs.writeResultToFile(outputFile + ".csv");
        eecbs.writeIterStatsToFile(statsFile);
    }
    else
    {
        cerr << "Solver " << solverType << " does not exist!" << endl;
        exit(-1);
    }

    return paths;
}



std::vector<std::list<std::pair<int,int>>> MAPFPlanner::ECBSplan(int limit, std::vector<int> start_locations, std::vector<int> goal_locations) {
    high_level_solver_type s = high_level_solver_type::EES;
    EECBS_PREFIX_heuristics_type h = EECBS_PREFIX_heuristics_type::WDG;
    EECBS_PREFIX_heuristics_type h_hat = EECBS_PREFIX_heuristics_type::GLOBAL; // inadmissible heuristics
    conflict_selection conflict = conflict_selection::EARLIEST;
    node_selection n = node_selection::NODE_CONFLICTPAIRS;

    ///////////////////////////////////////////////////////////////////////////
    EECBS_PREFIX_Instance instance;

    instance.num_of_cols = env->cols;
    instance.num_of_rows = env->rows;
    instance.map_size = instance.num_of_cols*instance.num_of_rows;
    instance.my_map = env->map;

    instance.num_of_agents = env->num_of_agents;
    std::unordered_map<int, int> goal_location_exists;
    
    // findStartGoalLocations(instance.start_locations, instance.goal_locations);
    instance.start_locations = start_locations;
    instance.goal_locations = goal_locations;
	for (int i = 0; i < env->num_of_agents; i++) {
		if (instance.start_locations[i] == instance.goal_locations[i]) {
			// std::cout << "same start goal agent " << i << " " << instance.getRowCoordinate(instance.start_locations[i]) << "," <<  instance.getColCoordinate(instance.start_locations[i]) << std::endl;
			continue;
		}
		// std::cout << "start agent " << i << " " << instance.getRowCoordinate(instance.start_locations[i]) << "," <<  instance.getColCoordinate(instance.start_locations[i]);
		// std::cout << "\t goal agent " << i << " " << instance.getRowCoordinate(instance.goal_locations[i]) << "," <<  instance.getColCoordinate(instance.goal_locations[i]) << std::endl;
	}

    int restart = 0;
    int runs = 1 + restart;
    //////////////////////////////////////////////////////////////////////
    // initialize the solver

    ECBS ecbs(instance, true, 0);
    ecbs.setPrioritizeConflicts(true);
    ecbs.setDisjointSplitting(true);
    ecbs.setBypass(true);
    ecbs.setRectangleReasoning(true);
    ecbs.setCorridorReasoning(true);
    ecbs.setHeuristicType(h, h_hat);
    ecbs.setTargetReasoning(false);
    ecbs.setMutexReasoning(false);
    ecbs.setConflictSelectionRule(conflict);
    ecbs.setNodeSelectionRule(n);
    ecbs.setSavingStats(false);
    ecbs.setHighLevelSolver(s, 1.18);
    //////////////////////////////////////////////////////////////////////
    // run
    double runtime = 0;
    int lowerbound = 0;
    int cutoffTime = limit;

    std::vector<std::list<std::pair<int,int>>> paths(env->num_of_agents);
    
    try {
        for (int i = 0; i < runs; i++)
        {
            ecbs.clear();
            ecbs.solve(cutoffTime / runs, lowerbound);
            runtime += ecbs.runtime;
            if (ecbs.solution_found) {
                for (int i = 0; i < instance.num_of_agents; i++) {
                    for (int j = 0; j < ecbs.paths[i]->size(); j++) {
                        auto t = ecbs.paths[i]->at(j);
    
                        paths[i].emplace_back(
                        instance.getRowCoordinate(t.location), instance.getColCoordinate(t.location)
                        );
                    }
                }				
                break;
            }
            lowerbound = ecbs.getLowerBound();
            ecbs.randomRoot = true;
            cout << "Failed to find solutions in Run " << i << endl;
        }
    
        ecbs.runtime = runtime;
        ecbs.clearSearchEngines();
    } 
    catch (...) {
        std::cerr << "Exception caught: "<< std::endl;
    }

    return paths;
}


std::vector<std::list<std::pair<int,int>>> MAPFPlanner::LACAMplan(int limit, std::vector<int> start_locations, std::vector<int> goal_locations) {
	const std::string map_name = "default_map.txt";      
	const std::string scen_name = "";                    
	const std::string num_str = "1";                                   
	const std::string verbose_str = "0";                              
	const std::string output_name = "./build/result.txt";  
	const bool log_short = false; 

	// solver parameters defaults
	const bool flg_no_all = true;
	const bool flg_no_star = false;
	const std::string random_insert_prob1_str = "0.001";
	const std::string random_insert_prob2_str = "0.01";
	const bool random_insert_init_node = false;
	const bool flg_no_swap = false;
	const bool flg_no_multi_thread = false;
	const std::string pibt_num_str = "10";
	const bool flg_no_scatter = false;
	const std::string scatter_margin_str = "10";
	const bool flg_no_refiner = false;
	const std::string refiner_num_str = "4";
	const std::string recursive_rate_str = "0.2";
	const std::string recursive_time_limit_str = "1";
	const std::string checkpoints_duration_str = "5";

	// Convert string parameters to numeric types
	const auto verbose = std::stoi(verbose_str);
	const auto seed = env->seed;
	const auto N = env->num_of_agents;

    // std::cout << "\nnumber of agents " << N << std::endl;
    // std::cout << "size of start locations " << start_locations.size() << std::endl;
    // std::cout << "size of goal locations " << goal_locations.size() << std::endl;

	// Set solver parameters based on defaults
	LACAM_PREFIX_Planner::FLG_SWAP = !flg_no_swap && !flg_no_all;
	LACAM_PREFIX_Planner::FLG_STAR = !flg_no_star && !flg_no_all;
	LACAM_PREFIX_Planner::FLG_MULTI_THREAD = !flg_no_multi_thread && !flg_no_all;
	LACAM_PREFIX_Planner::PIBT_NUM = flg_no_all ? 1 : std::stoi(pibt_num_str);
	LACAM_PREFIX_Planner::FLG_REFINER = !flg_no_refiner && !flg_no_all;
	LACAM_PREFIX_Planner::REFINER_NUM = std::stoi(refiner_num_str);
	LACAM_PREFIX_Planner::FLG_SCATTER = !flg_no_scatter && !flg_no_all;
	LACAM_PREFIX_Planner::SCATTER_MARGIN = std::stoi(scatter_margin_str);
	LACAM_PREFIX_Planner::RANDOM_INSERT_PROB1 = flg_no_all ? 0 : std::stof(random_insert_prob1_str);
	LACAM_PREFIX_Planner::RANDOM_INSERT_PROB2 = flg_no_all ? 0 : std::stof(random_insert_prob2_str);
	LACAM_PREFIX_Planner::FLG_RANDOM_INSERT_INIT_NODE = random_insert_init_node && !flg_no_all;
	LACAM_PREFIX_Planner::RECURSIVE_RATE = flg_no_all ? 0 : std::stof(recursive_rate_str);
	LACAM_PREFIX_Planner::RECURSIVE_TIME_LIMIT = flg_no_all ? 0 : std::stof(recursive_time_limit_str) * 1000;
	LACAM_PREFIX_Planner::CHECKPOINTS_DURATION = std::stof(checkpoints_duration_str) * 1000;

	// Solve the problem
    LACAM_PREFIX_Instance ins = LACAM_PREFIX_Instance(env->map, env->cols, env->rows, N);
	ins.starts.clear();
	ins.goals.clear();
    // std::vector<int> start_locations, goal_locations;

    // findStartGoalLocations(start_locations, goal_locations);
    
	// for (int i = 0; i < env->num_of_agents; i++) {
	// 	if (start_locations[i] == goal_locations[i]) {
	// 		// std::cout << "same start goal agent " << i << " " << get_y(start_locations[i]) << "," <<  get_x(start_locations[i]) << std::endl;
	// 		continue;
	// 	}
	// 	// std::cout << "start agent " << i << " " << get_y(start_locations[i]) << "," <<  get_x(start_locations[i]);
	// 	// std::cout << "\t goal agent " << i << " " << get_y(goal_locations[i]) << "," <<  get_x(goal_locations[i]) << std::endl;
	// }

	for (int i = 0; i < env->num_of_agents; i++) {
		auto start = std::find_if(ins.G->V.begin(), ins.G->V.end(),
        [&](const LACAM_PREFIX_Vertex* n) {
            return n->index == start_locations[i];
        });
		if (start == ins.G->V.end()) {
			std::cerr << "Error: Start vertex not found for agent " << i << std::endl;
			std::cerr << "Start Location: " << env->curr_states.at(i).location << std::endl;
			continue; // Skip this agent
		}
		ins.starts.push_back(*start);

		auto goal = std::find_if(ins.G->V.begin(), ins.G->V.end(),
        [&](const LACAM_PREFIX_Vertex* n) {
            return n->index == goal_locations[i];
        });;

		if (goal == ins.G->V.end()) {
            std::cerr << "Error: Goal vertex not found for agent " << i << std::endl;
		    std::cerr << "Goal Location: " << env->goal_locations.at(i).front().first << std::endl;
            continue; // Skip this agent
        }
		
		ins.goals.push_back(*goal);
	}
    
	if (!ins.is_valid(1)) {
        return std::vector<std::list<std::pair<int,int>>>(N);
    }

	// Solve the problem
	const auto deadline = Deadline(6000);
	const auto solution = solve(ins, verbose - 1, &deadline, seed);
	const auto comp_time_ms = deadline.elapsed_ms();

	// failure
	if (solution.empty()) {
        info(1, verbose, "failed to solve");
		return std::vector<std::list<std::pair<int,int>>>(N);
	}

	// check feasibility
	if (!is_feasible_solution(ins, solution, verbose)) {
        info(0, verbose, "invalid solution");
        return std::vector<std::list<std::pair<int,int>>>(N);
	}

	// Post processing: print stats and write log
	// print_stats(verbose, &deadline, *ins, solution, comp_time_ms);
	// make_log(*ins, solution, output_name, comp_time_ms, map_name, seed, log_short);
	
	std::vector<std::list<std::pair<int,int>>> paths(N);
	for (const auto& s : solution) {
		for (int i = 0; i < s.size(); i++) {
			auto t = s[i];
			paths[i].emplace_back(
				get_y(t->index), get_x(t->index)
			);
		}
	}

    return paths;
}

void MAPFPlanner::getActions(vector<Action>& actions)
{
    actions = vector<Action>(env->curr_states.size(), Action::W);
	int num_finished = 0;
    std::unordered_map<int,bool> to_loc;
    for (int i = 0; i < env->num_of_agents; i++)
    {
        
        int stop_id = (*adg)[i].size();
		
		if (adg->past_locs[i] >= stop_id) {
            // if (!plannerFuture.valid()) {
            // }
            actions[i] = Action::W;
            num_finished++;
            continue;
        }

        auto& plan = (*adg)[i];
		// std:: cout << "past locs" << adg->past_locs[i] << std::endl;
		// std:: cout << "node" <<  plan[adg->past_locs[i]]->start.first << " " << plan[adg->past_locs[i]]->start.second << std::endl;
        std::shared_ptr<ADG_namespace::Node> node = plan[adg->past_locs[i]];
        if (node->status == ADG_namespace::node_status::COMPLETED) {
            continue;
        }
        // auto real_loc_matches = [&] () {
        //     return (get_y(env->curr_states[i].location) == node->start.first && get_x(env->curr_states[i].location) == node->start.second);
        // };


        Action action = determineAction(node->start, node->goal, env->curr_states[i].orientation);

        bool waiting_for_dependencies = false;
        for (auto d : node->incoming_edges) {
            if (auto dependency = d.lock()) {
                if (dependency->id != i && dependency->status != ADG_namespace::node_status::COMPLETED) {
                        action = action == Action::FW ? Action::W : action;
                        waiting_for_dependencies = true;
                        break;
                }
            }
        }

        //all dependencies are non-conflicting(non ongoing), and we can stay at the next location(which is current one)
        int linear_g = node->goal.first*env->cols+node->goal.second;
        if (!waiting_for_dependencies) {
                node->status = ADG_namespace::node_status::ONGOING;
                if (validateCompletion(action, node, i)) {
                    node->status = ADG_namespace::node_status::COMPLETED;
                }
            } 
                // else {
        //     linear_g = node->start.first*env->cols+node->start.second;
        // }

        if (node->status == ADG_namespace::node_status::COMPLETED) {
            // if (env->map[node->goal.first*env->cols+node->goal.second]) {
            //     actions.assign(env->num_of_agents, Action::W);
            //     adg.reset();
            //     return;
            // }
            // linear_g = node->goal.first*env->cols+node->goal.second;
            adg->past_locs[i]++;
            assert(adg->past_locs[i] <= (*adg)[i].size());
        }
        // if (to_loc[linear_g]) {
        //     actions.assign(env->num_of_agents, Action::W);
        //     adg.reset();
        //     return;
        // }

        // to_loc[linear_g] = true;
        
        actions[i] = action;

        int remaining = (*adg)[i].size() - adg->past_locs[i];
        if (remaining <= adg->lookahead &&
             (*adg)[i].size() >= adg->lookahead &&
            (!planner_future.valid() || planner_future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)) {
            replan_needed = true;
        }
    }

	if (num_finished == env->num_of_agents) {
		adg->is_finished = true;
		// adg_queue.pop();
	}
}
bool MAPFPlanner::validateCompletion(Action action, std::shared_ptr<ADG_namespace::Node> node, int agent_id) {
	const auto& t = env->curr_states[agent_id]; 
	std::pair<int,int> real_loc = std::make_pair(get_y(t.location),get_x(t.location));
	if (real_loc != node->start) {
		// // std::cout << "Agent " << agent_id << " real location" << real_loc.first << real_loc.second << " " << node->start.first << node->start.second << std::endl;
		// // std::cout << "Agent " << agent_id << " real location doesn't match" << std::endl;
		return false;
	}

	if (node->start == node->goal) return action == Action::W;

	int orientation = determineOrientation(node->goal.first -  node->start.first, node->goal.second -  node->start.second);

	if (action == Action::FW && t.orientation == orientation) return true;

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

void MAPFPlanner::readParameters() {
    planner = nullptr;

    if (env->solver == "eecbs") {
        planner = [this](int limit,  std::vector<int> start_locations, std::vector<int> goal_locations) {
            return ECBSplan(limit, start_locations, goal_locations); 
        };
    } 
	else if (env->solver  == "lacam3") {
        planner = [this](int limit,  std::vector<int> start_locations, std::vector<int> goal_locations) {
            return LACAMplan(limit, start_locations, goal_locations);
        };
    } 
    else {
        planner = [this](int limit,  std::vector<int> start_locations, std::vector<int> goal_locations) {
            return LNS2Plan(limit, start_locations, goal_locations);
        };
    }
    
    cmm_ct_active = true;
}
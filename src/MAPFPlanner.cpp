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
	readParameters("parameters.txt");
	return;
}


// plan using simple A* that ignores the time dimension
void MAPFPlanner::plan(int time_limit,vector<Action> & actions) 
{
    // use the remaining time after task schedule for path planning, -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int limit = time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
	// DefaultPlanner::plan(limit, actions, env);

	// if (!check) {
		// MAPFPlanner::LNS2Plan(limit);
	// }


 	if (adg_queue.empty()) {
		std::cerr << "ADG QUEUE EMPTY" << std::endl;
        // Solve with ECBS and create a new ADG
        // MAPFPlanner::ECBSplan(limit, nullptr);
		// MAPFPlanner::LACAMplan(limit);
		// MAPFPlanner::LNS2Plan(limit);
		planner(limit, nullptr);

    } else {
        std::shared_ptr<ADG_namespace::ADG> adg = adg_queue.front();
        if (adg->is_finished) {
            // Pop the finished ADG and run getActions with the new ADG
			// std::lock_guard<std::mutex> lock(queue_mutex);
			if (planner_thread && planner_thread->joinable()) {
				planner_thread->join();
				planner_thread.reset();
			}
	
            adg_queue.pop();
            if (!adg_queue.empty()) {
				if (commit_cut_ptr) commit_cut_ptr.reset();
                adg = adg_queue.front();
                getActions(actions, adg);
            }
        } else {
            getActions(actions, adg);
        }
    }
    return;
}


std::optional<int> getSecondLocation(const SharedEnvironment* env, int agent_id) {
    int task_id = env->curr_task_schedule[agent_id];
    if (task_id != -1 && env->task_pool.find(task_id) != env->task_pool.end()) {
        const Task& task = env->task_pool.at(task_id);
        if (task.locations.size() > 1) {
            return task.locations[task.idx_next_loc+1];
        }
    }
    return std::nullopt;
}
void MAPFPlanner::ECBSplan(int limit,std::shared_ptr<std::vector<std::shared_ptr<ADG_namespace::Node>>> commit_cut) {

		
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
	auto findNewGoalLocation = [&](int start) -> int {
		int j_d = 0;
		int multiplier = 1;
		int y = instance.getRowCoordinate(start), x = instance.getColCoordinate(start); 
		int nstart = y * env->cols + x;
		int ny = y, nx = x;
		std::vector<std::pair<int, int>> dirs = {{0, 1}, {0, -1}, {1, 0}, {-1, 0}, {1,1}, {1,-1}, {-1,1}, {-1,-1}};
		while (multiplier < 100) {
			int dy = dirs[j_d].first * multiplier, dx = dirs[j_d].second * multiplier; 
			ny = y + dy; nx = x + dx;
			nstart = ny * env->cols + nx;
			j_d = (j_d + 1) % dirs.size(); 
			if (j_d == 0) multiplier++;

			if (nx < 0 || nx >= env->cols || ny < 0 || ny >= env->rows) continue;
			if (goal_location_exists.count(nstart) == 0 && !env->map[nstart]) break;
		}
		return nstart;
	};

	if (!commit_cut) {
			for (int i = 0; i < env->num_of_agents; i++) {
				int start = env->curr_states.at(i).location;
				instance.start_locations.push_back(start);
				if (env->goal_locations[i].size() == 0 || goal_location_exists.count(env->goal_locations[i].front().first) > 0) {

					int newGoalLocation = findNewGoalLocation(start);
					instance.goal_locations.push_back(newGoalLocation);
					goal_location_exists[newGoalLocation] = 1;
					
					continue;
				}
				instance.goal_locations.push_back(env->goal_locations[i].front().first);
				goal_location_exists[env->goal_locations[i].front().first] = 1;
				
			}
	} else {
        for (int i = 0; i < env->num_of_agents; i++) {
			int start_y = (*adg_queue.front()).goals[i].first;
            int start_x = (*adg_queue.front()).goals[i].second;
            if ((*commit_cut)[i]) {
				start_y = (*commit_cut)[i]->goal.first;
				start_x = (*commit_cut)[i]->goal.second;
			}
            int start = start_y * env->cols + start_x;
			instance.start_locations.push_back(start);
			if (env->goal_locations[i].size() == 0 || goal_location_exists.count(env->goal_locations[i].front().first) > 0) {
				int newGoalLocation = findNewGoalLocation(start);
				instance.goal_locations.push_back(newGoalLocation);
				goal_location_exists[newGoalLocation] = 1;
				// instance.goal_locations.push_back(env->curr_states.at(i).location);
				continue;
			}
			instance.goal_locations.push_back(env->goal_locations[i].front().first);
			goal_location_exists[env->goal_locations[i].front().first] = 1;			


        }		
		std::cout << "reading commit cut finished" << std::endl;
	}

	for (int i = 0; i < env->num_of_agents; i++) {
		if (instance.start_locations[i] == instance.goal_locations[i]) {
			std::cout << "same start goal agent " << i << " " << instance.getRowCoordinate(instance.start_locations[i]) << "," <<  instance.getColCoordinate(instance.start_locations[i]) << std::endl;
			continue;
		}
		std::cout << "start agent " << i << " " << instance.getRowCoordinate(instance.start_locations[i]) << "," <<  instance.getColCoordinate(instance.start_locations[i]) << std::endl;
		std::cout << "goal agent " << i << " " << instance.getRowCoordinate(instance.goal_locations[i]) << "," <<  instance.getColCoordinate(instance.goal_locations[i]) << std::endl;
	}
 

		instance_num_agents = instance.num_of_agents;
		int restart = 0;
		int runs = 1 + restart;
		//////////////////////////////////////////////////////////////////////
		// initialize the solver

		ECBS ecbs(instance, true, 2);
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
		auto new_adg = std::make_shared<ADG_namespace::ADG>(paths);
		std::lock_guard<std::mutex> lock(queue_mutex);
		adg_queue.push(new_adg);
		new_adg->print();


		check = true;


		}
			catch(const std::exception& e){
			std::cout<<"this is causing issues" << std::endl;
		}


}
void MAPFPlanner::LNS2Plan(int limit, std::shared_ptr<std::vector<std::shared_ptr<ADG_namespace::Node>>> commit_cut)
{
	std::cout << "LNS PLAN" << std::endl;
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
    double cutoffTime = limit;                   // cutoff time in seconds
    int screen = 1;                               // screen option (0: none; 1: LNS results; etc.)
    int seed = !adg_queue.empty() ? (*adg_queue.front()).lookahead : 0;                                 // random seed (0 by default)

    // Solver selection and options.
    string solverType = "LNS";                    // choose among "LNS", "A-BCBS", "A-EECBS"
    bool sipp = true;                             // use SIPP as the single-agent solver

    // Parameters for LNS.
    bool initLNS = true;                          // use LNS for initial solutions if needed
    int neighborSize = 8;                         // size of the neighborhood
    int maxIterations = 0;                        // maximum number of iterations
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
    srand(seed); // Note: If seed is zero this call may be redundant.

    // Create the instance from the map and agents files.
    // Instance instance(mapFile, agentsFile, agentNum);
	LNS2_PREFIX_Instance instance;
	
	instance.my_map = env->map;
	instance.num_of_cols = env->cols;
	instance.num_of_rows = env->rows;
	instance.map_size = instance.num_of_cols*instance.num_of_rows;
	instance.num_of_agents = env->num_of_agents;

	std::unordered_map<int, int> goal_location_exists;
	auto findNewGoalLocation = [&](int start) -> int {
		int j_d = 0;
		int multiplier = 1;
		int y = instance.getRowCoordinate(start), x = instance.getColCoordinate(start); 
		int nstart = y * env->cols + x;
		int ny = y, nx = x;
		std::vector<std::pair<int, int>> dirs = {{0, 1}, {0, -1}, {1, 0}, {-1, 0}, {1,1}, {1,-1}, {-1,1}, {-1,-1}};
		while (multiplier < 100) {
			int dy = dirs[j_d].first * multiplier, dx = dirs[j_d].second * multiplier; 
			ny = y + dy; nx = x + dx;
			nstart = ny * env->cols + nx;
			j_d = (j_d + 1) % dirs.size(); 
			if (j_d == 0) multiplier++;

			if (nx < 0 || nx >= env->cols || ny < 0 || ny >= env->rows) continue;
			if (goal_location_exists.count(nstart) == 0 && !env->map[nstart]) break;
		}
		return nstart;
	};

	if (!commit_cut) {
			for (int i = 0; i < env->num_of_agents; i++) {
				int start = env->curr_states.at(i).location;
				instance.start_locations.push_back(start);
				if (env->goal_locations[i].size() == 0 || goal_location_exists.count(env->goal_locations[i].front().first) > 0) {

					int newGoalLocation = findNewGoalLocation(start);
					instance.goal_locations.push_back(newGoalLocation);
					goal_location_exists[newGoalLocation] = 1;
					
					continue;
				}
				instance.goal_locations.push_back(env->goal_locations[i].front().first);
				goal_location_exists[env->goal_locations[i].front().first] = 1;
				
			}
	} else {
        for (int i = 0; i < env->num_of_agents; i++) {
			int start_y = (*adg_queue.front()).goals[i].first;
            int start_x = (*adg_queue.front()).goals[i].second;
            if ((*commit_cut)[i]) {
				start_y = (*commit_cut)[i]->goal.first;
				start_x = (*commit_cut)[i]->goal.second;
			}
            int start = start_y * env->cols + start_x;
			instance.start_locations.push_back(start);
			if (env->goal_locations[i].size() == 0 || goal_location_exists.count(env->goal_locations[i].front().first) > 0) {
				int newGoalLocation = findNewGoalLocation(start);
				instance.goal_locations.push_back(newGoalLocation);
				goal_location_exists[newGoalLocation] = 1;
				// instance.goal_locations.push_back(env->curr_states.at(i).location);
				continue;
			}
			instance.goal_locations.push_back(env->goal_locations[i].front().first);
			goal_location_exists[env->goal_locations[i].front().first] = 1;			


        }		
		std::cout << "reading commit cut finished" << std::endl;
	}

	for (int i = 0; i < env->num_of_agents; i++) {
		if (instance.start_locations[i] == instance.goal_locations[i]) {
			std::cout << "same start goal agent " << i << " " << instance.getRowCoordinate(instance.start_locations[i]) << "," <<  instance.getColCoordinate(instance.start_locations[i]) << std::endl;
			continue;
		}
		std::cout << "start agent " << i << " " << instance.getRowCoordinate(instance.start_locations[i]) << "," <<  instance.getColCoordinate(instance.start_locations[i]) << std::endl;
		std::cout << "goal agent " << i << " " << instance.getRowCoordinate(instance.goal_locations[i]) << "," <<  instance.getColCoordinate(instance.goal_locations[i]) << std::endl;
	}
 


    // Choose and run the solver based on the default selection.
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
        bool succ = lns.run();
        if (succ)
        {
			paths = std::vector< std::list<std::pair<int,int>>>(instance.num_of_agents);
			for (const auto &agent : lns.agents)
			{
				for (const auto &state : agent.path)
					paths[agent.id].emplace_back(instance.getRowCoordinate(state.location),instance.getColCoordinate(state.location));
			}
			if (commit_cut) std::cout << "creating adg in commit_cut" << std::endl;
			auto new_adg = std::make_shared<ADG_namespace::ADG>(paths);
			std::lock_guard<std::mutex> lock(queue_mutex);
			// planning_time_sum += static_cast<int>(lns.runtime * 100);
			// planning_runs++;
			// new_adg->lookahead = planning_time_sum / planning_runs;
			adg_queue.push(new_adg);
			// new_adg->print();


			check = true;
            lns.validateSolution();
            lns.writePathsToFile(outputPathsFile);
        }
        lns.writeResultToFile(outputFile);
        lns.writeIterStatsToFile(statsFile);
    }
    else if (solverType == "A-BCBS")  // Anytime BCBS (w, 1)
    {
        LNS2_PREFIX_AnytimeBCBS bcbs(instance, cutoffTime, screen);
        bcbs.run();
        bcbs.validateSolution();
        bcbs.writeResultToFile(outputFile + ".csv");
        bcbs.writeIterStatsToFile(statsFile);
		paths = std::vector< std::list<std::pair<int,int>>>(instance.num_of_agents);

		for (int i = 0; i < instance.num_of_agents; i++) {
			for (int j = 0; j < bcbs.solution[i].size(); j++) {
				auto t = bcbs.solution[i].at(j);
				paths[i].emplace_back(instance.getRowCoordinate(t.location),instance.getColCoordinate(t.location));
			}
		}					

		auto new_adg = std::make_shared<ADG_namespace::ADG>(paths);
		std::lock_guard<std::mutex> lock(queue_mutex);
		planning_time_sum += static_cast<int>(bcbs.runtime * 100);
		planning_runs++;
		new_adg->lookahead = planning_time_sum / planning_runs;
		adg_queue.push(new_adg);
		new_adg->print();

    }
    else if (solverType == "A-EECBS")  // Anytime EECBS
    {
        LNS2_PREFIX_AnytimeEECBS eecbs(instance, cutoffTime, screen);
        eecbs.run();
        eecbs.validateSolution();
		paths = std::vector< std::list<std::pair<int,int>>>(instance.num_of_agents);

		for (int i = 0; i < instance.num_of_agents; i++) {
			for (int j = 0; j < eecbs.solution[i].size(); j++) {
				auto t = eecbs.solution[i].at(j);
				paths[i].emplace_back(instance.getRowCoordinate(t.location),instance.getColCoordinate(t.location));
			}
		}					

		auto new_adg = std::make_shared<ADG_namespace::ADG>(paths);
		std::lock_guard<std::mutex> lock(queue_mutex);
		planning_time_sum += static_cast<int>(eecbs.runtime * 100);
		planning_runs++;
		new_adg->lookahead = planning_time_sum / planning_runs;
		adg_queue.push(new_adg);
		new_adg->print();


		check = true;	
        eecbs.writeResultToFile(outputFile + ".csv");
        eecbs.writeIterStatsToFile(statsFile);
    }
    else
    {
        cerr << "Solver " << solverType << " does not exist!" << endl;
        exit(-1);
    }
}
void MAPFPlanner::LACAMplan(int limit,std::shared_ptr<std::vector<std::shared_ptr<ADG_namespace::Node>>> commit_cut) {
	const std::string map_name = "default_map.txt";      
	const std::string scen_name = "";                    
	const std::string num_str = "1";                 
	const std::string seed_str = "0";                    
	const std::string verbose_str = "0";                   
	const std::string time_limit_sec_str = "3";            
	const std::string output_name = "./build/result.txt";  
	const bool log_short = false; 

	// solver parameters defaults
	const bool flg_no_all = false;
	const bool flg_no_star = true;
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
	const auto time_limit_sec = limit;
	const int seed = !adg_queue.empty() ? (*adg_queue.front()).lookahead : 0;
	const auto N = env->num_of_agents;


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

	if  (!ins)
		ins = std::make_shared<LACAM_PREFIX_Instance>(env->map, env->cols, env->rows, N);
	// const auto V_size = 
	ins->starts.clear();
	ins->goals.clear();
	std::unordered_map<int, int> goal_location_exists;
    for (int i = 0; i < env->num_of_agents; i++) {
		int lin_start = env->curr_states.at(i).location;
	

		if  (commit_cut) {
			int start_y = (*adg_queue.front()).goals[i].first;
            int start_x = (*adg_queue.front()).goals[i].second;
			
            if ((*commit_cut)[i]) {
				start_y = (*commit_cut)[i]->goal.first;
				start_x = (*commit_cut)[i]->goal.second;
			}
			lin_start = start_y * env->cols + start_x;
		}

        auto start = std::find_if(ins->G->V.begin(), ins->G->V.end(),
            [&](const LACAM_PREFIX_Vertex* n) {
                return n->index == lin_start;
            });
        if (start == ins->G->V.end()) {
            std::cerr << "Error: Start vertex not found for agent " << i << std::endl;
            ins->starts.push_back(nullptr); // Handle error appropriately
            continue;
        }
        ins->starts.push_back(*start);
        int x = (*start)->x, y = (*start)->y;

		int lin_goal = lin_start;
        if (!env->goal_locations[i].empty()) {
			lin_goal = env->goal_locations[i].front().first;

        }
		// if (env->goal_locations[i].empty()) {
        //     ins->goals.push_back(*start);
        //     continue;
        // }
		// int lin_goal = env->goal_locations[i].front().first;
        auto goal = std::find_if(ins->G->V.begin(), ins->G->V.end(),
            [&](const LACAM_PREFIX_Vertex* n) {
                return n->index == lin_goal;
            });

        if (goal != ins->G->V.end() && !goal_location_exists.count((*goal)->index)) {
            ins->goals.push_back(*goal);
            goal_location_exists[(*goal)->index] = 1;
            continue;
        }

        // Handle duplicate or invalid goal
        std::cerr << "Duplicate or invalid goal for agent " << i << ". Finding alternative." << std::endl;
        const std::vector<std::pair<int, int>> dirs = {{0,1}, {0,-1}, {1,0}, {-1,0}, {1,1}, {1,-1}, {-1,1}, {-1,-1}};
        LACAM_PREFIX_Vertex* temp_goal = nullptr;
        const int max_attempts = 100;
        int attempts = 0;
        int multiplier = 1;

        while (!temp_goal && attempts < max_attempts) {
		
            for (const auto& [dy, dx] : dirs) {
                int new_x = x + dx * multiplier;
                int new_y = y + dy * multiplier;
                if (new_x < 0 || new_x >= env->cols || new_y < 0 || new_y >= env->rows) continue;

                int index = new_y * env->cols + new_x;
                auto it = std::find_if(ins->G->V.begin(), ins->G->V.end(),
                    [&](const LACAM_PREFIX_Vertex* v) {
                        return v->index == index;
                    });

                if (it != ins->G->V.end() && !goal_location_exists.count(index)) {
                    temp_goal = *it;
                    break;
                }
            }
            multiplier++;
            attempts++;
        }

        if (temp_goal) {
            ins->goals.push_back(temp_goal);
            goal_location_exists[temp_goal->index] = 1;
        } else {
            std::cerr << "Failed to find valid goal for agent " << i << ". Using start." << std::endl;
            ins->goals.push_back(*start);
            goal_location_exists[(*start)->index] = 1;
        }
    }
	if (!ins->is_valid(1)) return;

	// Solve the problem
	const auto deadline = Deadline(time_limit_sec * 1000);
	const auto solution = solve(*ins, verbose - 1, &deadline, seed);
	const auto comp_time_ms = deadline.elapsed_ms();




	// failure
	if (solution.empty()) {
		check = false;
		info(1, verbose, "failed to solve");
	} else {
		check = true;
	}
		

	// check feasibility
	if (!is_feasible_solution(*ins, solution, verbose)) {
	info(0, verbose, "invalid solution");
	}

	// Post processing: print stats and write log
	print_stats(verbose, &deadline, *ins, solution, comp_time_ms);
	make_log(*ins, solution, output_name, comp_time_ms, map_name, seed, log_short);
	paths = std::vector< std::list<std::pair<int,int>>>(N);
	int smallest_path_length = INT_MAX;
	for (const auto& s : solution) {
		for (int i = 0; i < s.size(); i++) {
			auto t = s[i];
			// if (t->index == ins->goals[i]->index) {
			// 	// std::cout << "index" << t->index << std::endl;
			// 	if (paths[i].back() == std::make_pair(t->x, t->y)) {
			// 		for (auto& p : paths[i]) {
			// 		std::cout<< "i: " << i << "(" << p.first << ',' << p.second << ") ";
			// 		}
			// 		std::cout<<std::endl;
			// 		continue;
			// 	}
			// }
			 
			paths[i].emplace_back(
				t->x, t->y
			);
			// std::cout<< "i: " << i << "(" << t->x << ',' << t->y << ") ";
		}
		// std::cout << std::endl;
		if (smallest_path_length > s.size()) smallest_path_length =  s.size();
	}
	// std::lock_guard<std::mutex> lock(queue_mutex);
	if (check) {
		
		auto new_adg = std::make_shared<ADG_namespace::ADG>(paths);
		// planning_time_sum += static_cast<int>((comp_time_ms/60));
		// planning_time_sum*=2;
		// planning_runs++;
		// new_adg->lookahead = smallest_path_length;
		// planning_time_sum = new_adg->lookahead;
		std::cout << "lookahead " << new_adg->lookahead << std::endl; 

		// new_adg->print();
		adg_queue.push(new_adg);
	}
}

void MAPFPlanner::getActions(vector<Action>& actions, std::shared_ptr<ADG_namespace::ADG> adg)
{

	auto get_x = [&](int k) { return k % env->cols; };
  	auto get_y = [&](int k) { return k / env->cols; };
    actions = vector<Action>(env->curr_states.size(), Action::NA);
	int num_finished = 0;
    for (int i = 0; i < env->num_of_agents; i++)
    {
		int stop_id = (*adg)[i].size();
		if (commit_cut_ptr && commit_cut_ptr->at(i)) {
			stop_id = commit_cut_ptr->at(i)->timestep+1;
		}

		auto curr_loc = lineariseCoords(env->curr_states[i].location);
		// std::cout << "agent " << i << " stop loc" << stop_loc.first << stop_loc.second << " curr loc" << curr_loc.first << curr_loc.second << "past loc " << adg->past_locs[i] << std::endl;
        // if (curr_loc == stop_loc  ||  adg->past_locs[i] >= (*adg)[i].size()) {
		if (adg->past_locs[i] >= stop_id) {

			actions[i] = Action::W;
			num_finished++;
			// std::cout << "agent finished " << i << std::endl;
            continue;
        }
		if (curr_loc != (*adg)[i][adg->past_locs[i]]->start) {
			std::cout << "Agent " << i << " real location doesn't match" << std::endl;
			std::cout << "Agent " << i << " real location" << lineariseCoords(env->curr_states[i].location).first << "," << lineariseCoords(env->curr_states[i].location).second << std::endl;
			std::cout << "Agent " << i << " adg location " << (*adg)[i][adg->past_locs[i]]->start.first << "," << (*adg)[i][adg->past_locs[i]]->start.second << std::endl;
			continue;
			// adg->print();
			// adg->past_locs[i]--;
			// (*adg)[i][adg->past_locs[i]]->status = ADG_namespace::node_status::STAGED;
		}

        auto& plan = (*adg)[i];
		// std:: cout << "past locs" << adg->past_locs[i] << std::endl;
		// std:: cout << "node" <<  plan[adg->past_locs[i]]->start.first << " " << plan[adg->past_locs[i]]->start.second << std::endl;
        std::shared_ptr<ADG_namespace::Node> node = plan[adg->past_locs[i]];
        Action action = determineAction(node->start, node->goal, env->curr_states[i].orientation);

        bool waiting_for_dependencies = false;
        for (auto dependency : node->incoming_edges) {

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
			if (cmm_ct_active && (*adg)[i].size() - adg->past_locs[i] == adg->lookahead && !commit_cut_ptr) {
				// if (!commit_cut_ptr) {
				std::cout << "Happened at " << node->id << " start: " << node->start.first << "," << node->start.second << std::endl;
				// std::vector<std::shared_ptr<ADG_namespace::Node>> cut;
				// for (int i=0;i<env->num_of_agents; i++) {
				// 	cut.push_back((*adg)[i].back());
				// }
				commit_cut_ptr = std::make_shared<std::vector<std::shared_ptr<ADG_namespace::Node>>>(adg->computeCommitCut());
				// commit_cut_ptr = std::make_shared<std::vector<std::shared_ptr<ADG_namespace::Node>>>(cut);

				planner_thread = std::make_unique<std::thread>([this]() {
					planner(60, commit_cut_ptr); 
				});
			}
        }


        actions[i] = action;
    }

	if (num_finished == env->num_of_agents) {
		adg->is_finished = true;
		// adg_queue.pop();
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

void MAPFPlanner::readParameters(std::string file) {
    planner = nullptr;
    cmm_ct_active = false;
    
    std::ifstream p_file(file);
    if (!p_file.is_open()) {
        std::cerr << "ERROR: Could not open " << file << std::endl;
        return;
    }
    
    std::string line;
    boost::char_separator<char> sep(":");
    std::string planner_str = "";
    int cmm_ct = 0;
    
    while (std::getline(p_file, line)) {
        std::cout << "Reading line: " << line << std::endl;
        boost::tokenizer<boost::char_separator<char>> tok(line, sep);
        auto tok_iter = tok.begin();
        if (tok_iter != tok.end()) {
            std::string key = *tok_iter;
            // Trim whitespace
            key.erase(0, key.find_first_not_of(" \t"));
            key.erase(key.find_last_not_of(" \t") + 1);
            
            if (key == "Planner" && ++tok_iter != tok.end()) {
                planner_str = *tok_iter;
                planner_str.erase(0, planner_str.find_first_not_of(" \t"));
                planner_str.erase(planner_str.find_last_not_of(" \t") + 1);
                std::cout << "Found planner: " << planner_str << std::endl;
            } else if (key == "Commit cut" && ++tok_iter != tok.end()) {
                std::string value = *tok_iter;
                value.erase(0, value.find_first_not_of(" \t"));
                value.erase(value.find_last_not_of(" \t") + 1);
                cmm_ct = std::stoi(value);
                std::cout << "Found commit cut: " << cmm_ct << std::endl;
            }
        }
    }
    p_file.close();
    
    std::transform(planner_str.begin(), planner_str.end(), planner_str.begin(),
                  [](unsigned char c){ return std::tolower(c); });
    std::cout << "Using planner: " << planner_str << std::endl;
    
    if (planner_str == "lns2") {
        planner = [this](int limit, auto commit_cut) {
            LNS2Plan(limit, commit_cut);
        };
    } else if (planner_str == "lacam3") {
        planner = [this](int limit, auto commit_cut) {
            LACAMplan(limit, commit_cut);
        };
    } else {
        std::cerr << "ERROR: Unknown planner type '" << planner_str << "'" << std::endl;
        planner = [this](int limit, auto commit_cut) {
            LNS2Plan(limit, commit_cut);
        };
    }
    
    cmm_ct_active = static_cast<bool>(cmm_ct);
}
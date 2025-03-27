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

	if (planner_thread && planner_thread->joinable()) {
		planner_thread->join();
		planner_thread.reset();

	}
 	if (adg_queue.empty()) {
		std::cerr << "ADG QUEUE EMPTY" << std::endl;
        // Solve with ECBS and create a new ADG
        // MAPFPlanner::ECBSplan(limit, nullptr);
		// MAPFPlanner::LACAMplan(limit);
		// MAPFPlanner::LNS2Plan(limit);
		std::vector< std::list<std::pair<int,int>>> paths;
		planner(limit, paths);
		auto adg = std::make_shared<ADG_namespace::ADG>(paths);
		adg->print();
		ADG_namespace::ADG new_plan(env->num_of_agents);
		// int adg_idx = agent_adg_index[0];
		// auto adg = adg_queue[adg_idx];
		std::pair<int, int> smallest; // first - agent id, second - cutoff
		while (!adg->is_finished) {
			getActions(actions);
			for (int i = 0; i < env->num_of_agents; i++) {
				ADG_namespace::Node adg_node;
				adg_node.start = (*adg)[i][adg->past_locs[i]]->start;
				newNode node = std::make_pair(adg_node, actions[i]);
				new_plan[i].push_back(node);
			};
		}
		// agent_adg_index.clear();
		// adg_queue.pop_back();

    } else {

		// getActions(actions);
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

void MAPFPlanner::findStartGoalLocations(std::vector<int>& start_locations, std::vector<int>& goal_locations){
	std::unordered_map<int, int> goal_location_exists;
	auto findNewGoalLocation = [&](int start) -> int {
		int j_d = 0;
		int multiplier = 1;
		int y = get_y(start), x = get_x(start); 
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

	if (adg_queue.empty()) {
			for (int i = 0; i < env->num_of_agents; i++) {
				int start = env->curr_states.at(i).location;
				start_locations.push_back(start);
				if (env->goal_locations[i].size() == 0 || goal_location_exists.count(env->goal_locations[i].front().first) > 0) {

					int newGoalLocation = findNewGoalLocation(start);
					goal_locations.push_back(newGoalLocation);
					goal_location_exists[newGoalLocation] = 1;
					
					continue;
				}
				goal_locations.push_back(env->goal_locations[i].front().first);
				goal_location_exists[env->goal_locations[i].front().first] = 1;
				
			}
	} else {
        for (int i = 0; i < env->num_of_agents; i++) {
			auto commit_cut = adg_queue.at(agent_adg_index[i])->commit_cut;
			int start_y = (*adg_queue.at(agent_adg_index[i])).goals[i].first;
            int start_x = (*adg_queue.at(agent_adg_index[i])).goals[i].second;
            if ((commit_cut)[i]) {
				start_y = (commit_cut)[i]->goal.first;
				start_x = (commit_cut)[i]->goal.second;
			}
            int start = start_y * env->cols + start_x;
			start_locations.push_back(start);
			int goal = env->goal_locations[i].front().first;
			if (start == goal) {
				auto t = getSecondLocation(env, i);
				goal = t ? *t : goal;
			}
			if (env->goal_locations[i].size() == 0 || goal_location_exists.count(goal) > 0) {
				int newGoalLocation = findNewGoalLocation(start);
				goal_locations.push_back(newGoalLocation);
				goal_location_exists[newGoalLocation] = 1;
				// instance.goal_locations.push_back(env->curr_states.at(i).location);
				continue;
			}

			goal_locations.push_back(goal);
			goal_location_exists[goal] = 1;			


        }		
		std::cout << "reading commit cut finished" << std::endl;
	}	
}
void MAPFPlanner::LNS2Plan(int limit)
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
    int seed = 0;                                 // random seed (0 by default)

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

	findStartGoalLocations(instance.start_locations, instance.goal_locations);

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
		adg_queue.push_back(new_adg);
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
		adg_queue.push_back(new_adg);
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

void MAPFPlanner::getActions(vector<Action>& actions)
{
    actions = vector<Action>(env->curr_states.size(), Action::NA);
	int num_finished = 0;
	if (agent_adg_index.size() != env->num_of_agents) {
        agent_adg_index.resize(env->num_of_agents, 0);
    }
    for (int i = 0; i < env->num_of_agents; i++)
    {
		int adg_idx = agent_adg_index[i];
		auto& adg = adg_queue[adg_idx];
		int stop_id = (*adg)[i].size();
		if (!adg->commit_cut.empty() && adg->commit_cut.at(i)) {
			stop_id = adg->commit_cut.at(i)->timestep+1;
		}
		
		if (adg->past_locs[i] >= stop_id) {
			// if (adg_idx + 1 < adg_queue.size()) {
			// 	agent_adg_index[i]++;
			// 	adg = adg_queue[adg_idx + 1];
			// } else {
			// 	continue;
			// }
			actions[i] = Action::W;
			num_finished++;
            continue;
        }
		std::cout << "ADG index: " << adg_idx << std::endl;
		std::cout << "Agent " << i << " real location" << lineariseCoords(env->curr_states[i].location).first << "," << lineariseCoords(env->curr_states[i].location).second << std::endl;
		std::cout << "Agent " << i << " adg location " << (*adg)[i][adg->past_locs[i]]->start.first << "," << (*adg)[i][adg->past_locs[i]]->start.second << std::endl;
		std::cout << std::endl << std::endl;
		auto curr_loc = lineariseCoords(env->curr_states[i].location);
		if (curr_loc != (*adg)[i][adg->past_locs[i]]->start) {
			std::cout << "Agent " << i << " real location doesn't match" << std::endl;
			std::cout << "Agent " << i << " real location" << lineariseCoords(env->curr_states[i].location).first << "," << lineariseCoords(env->curr_states[i].location).second << std::endl;
			std::cout << "Agent " << i << " adg location " << (*adg)[i][adg->past_locs[i]]->start.first << "," << (*adg)[i][adg->past_locs[i]]->start.second << std::endl;
			return;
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
			if (cmm_ct_active && (*adg)[i].size() - adg->past_locs[i] == adg->lookahead && adg->commit_cut.empty() && checkAllAgentsSameAdg()) {

				std::cout << "Happened at " << node->id << " start: " << node->start.first << "," << node->start.second << std::endl;
				adg->computeCommitCut();
				// std::shared_ptr<std::vector<std::shared_ptr<ADG_namespace::Node>>> commit_cut_ptr = std::make_shared<std::vector<std::shared_ptr<ADG_namespace::Node>>>(adg->commit_cut);
				planner_thread = std::make_unique<std::thread>([this]() {

					planner(1000); 
				});
			}
        }


        actions[i] = action;
    }
	int adg_idx = agent_adg_index[0];
	auto& adg = adg_queue[adg_idx];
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
        planner = [this](int limit) {
            LNS2Plan(limit);
        };
    } 
	// else if (planner_str == "lacam3") {
    //     planner = [this](int limit, auto commit_cut) {
    //         LACAMplan(limit, commit_cut);
    //     };
    // } else {
    //     std::cerr << "ERROR: Unknown planner type '" << planner_str << "'" << std::endl;
    //     planner = [this](int limit, auto commit_cut) {
    //         LNS2Plan(limit, commit_cut);
    //     };
    // }
    
    cmm_ct_active = static_cast<bool>(cmm_ct);
}
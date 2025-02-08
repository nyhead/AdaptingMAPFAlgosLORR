#pragma once
#include "lns2_common.h"
#include "lns2_SpaceTimeAStar.h"
#include "lns2_SIPP.h"

struct LNS2_PREFIX_Agent
{
    int id;
    LNS2_PREFIX_SingleAgentSolver* path_planner = nullptr; // start, goal, and heuristics are stored in the path planner
    LNS2_PREFIX_Path path;

    LNS2_PREFIX_Agent(const LNS2_PREFIX_Instance& instance, int id, bool sipp) : id(id)
    {
        if(sipp)
            path_planner = new LNS2_PREFIX_SIPP(instance, id);
        else
            path_planner = new LNS2_PREFIX_SpaceTimeAStar(instance, id);
    }
    ~LNS2_PREFIX_Agent(){ delete path_planner; }

    int getNumOfDelays() const
    {
        return (int) path.size() - 1 - path_planner->my_heuristic[path_planner->start_location];
    }
};

struct Neighbor
{
    vector<int> agents;
    int sum_of_costs;
    int old_sum_of_costs;
    set<pair<int, int>> colliding_pairs;  // id1 < id2
    set<pair<int, int>> old_colliding_pairs;  // id1 < id2
    vector<LNS2_PREFIX_Path> old_paths;
};

class LNS2_PREFIX_BasicLNS
{
public:
    // statistics
    int num_of_failures = 0; // #replanning that fails to find any solutions
    list<LNS2_PREFIX_IterationStats> iteration_stats; //stats about each iteration
    double runtime = 0;
    double average_group_size = -1;
    int sum_of_costs = 0;

    LNS2_PREFIX_BasicLNS(const LNS2_PREFIX_Instance& instance, double time_limit, int neighbor_size, int screen);
    virtual string getSolverName() const = 0;
protected:
    // input params
    const LNS2_PREFIX_Instance& instance; // avoid making copies of this variable as much as possible
    double time_limit;
    double replan_time_limit; // time limit for replanning
    int neighbor_size;
    int screen;

    // adaptive LNS2_PREFIX_LNS
    bool ALNS = false;
    double decay_factor = -1;
    double reaction_factor = -1;
    vector<double> destroy_weights;
    int selected_neighbor;

    // helper variables
    high_resolution_clock::time_point start_time;
    Neighbor neighbor;

    void rouletteWheel();
};
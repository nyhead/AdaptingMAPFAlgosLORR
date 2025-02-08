#pragma once
#include "lns2_Instance.h"


class LNS2_PREFIX_AnytimeEECBS
{
public:
    vector<LNS2_PREFIX_Path> solution;
    list<LNS2_PREFIX_IterationStats> iteration_stats; //stats about each iteration
    double preprocessing_time = 0;
    double runtime = 0;
    int sum_of_costs = MAX_COST;
    int sum_of_costs_lowerbound = 0;
    int sum_of_distances = -1;
    LNS2_PREFIX_AnytimeEECBS(const LNS2_PREFIX_Instance& instance, double time_limit, int screen) :
            instance(instance), time_limit(time_limit), screen(screen) {}

    void run();
    void validateSolution() const;
    void writeIterStatsToFile(string file_name) const;
    void writeResultToFile(string file_name) const;
    string getSolverName() const { return "LNS2_PREFIX_AnytimeEECBS"; }

private:
    // intput params
    const LNS2_PREFIX_Instance& instance; // avoid making copies of this variable as much as possible
    double time_limit;
    int screen;
};

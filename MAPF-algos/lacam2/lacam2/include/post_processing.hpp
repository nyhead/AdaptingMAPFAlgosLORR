/*
 * post processing, e.g., calculating solution quality
 */
#pragma once
#include "dist_table.hpp"
#include "instance.hpp"
#include "utils.hpp"

bool is_feasible_solution(const LACAM_PREFIX_Instance& ins, const LACAM_PREFIX_Solution& solution,
                          const int verbose = 0);
int get_makespan(const LACAM_PREFIX_Solution& solution);
int get_path_cost(const LACAM_PREFIX_Solution& solution, uint i);  // single-agent path cost
int get_sum_of_costs(const LACAM_PREFIX_Solution& solution);
int get_sum_of_loss(const LACAM_PREFIX_Solution& solution);
int get_makespan_lower_bound(const LACAM_PREFIX_Instance& ins, DistTable& D);
int get_sum_of_costs_lower_bound(const LACAM_PREFIX_Instance& ins, DistTable& D);
void print_stats(const int verbose, const LACAM_PREFIX_Instance& ins,
                 const LACAM_PREFIX_Solution& solution, const double comp_time_ms);
void make_log(const LACAM_PREFIX_Instance& ins, const LACAM_PREFIX_Solution& solution,
              const std::string& output_name, const double comp_time_ms,
              const std::string& map_name, const int seed,
              const std::string& additional_info,
              const bool log_short = false  // true -> paths not appear
);

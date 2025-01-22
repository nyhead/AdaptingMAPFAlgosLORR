/*
 * instance definition
 */
#pragma once
#include <random>

#include "graph.hpp"
#include "utils.hpp"

struct LACAM_PREFIX_Instance {
  const LACAM_PREFIX_Graph G;
  LACAM_PREFIX_Config starts;
  LACAM_PREFIX_Config goals;
  const uint N;  // number of agents

  // //for LORR24
  LACAM_PREFIX_Instance(const std::vector<int>& map, int width, int height, std::mt19937* MT,
           const uint _N = 1) : G(LACAM_PREFIX_Graph(map, width, height)), starts(LACAM_PREFIX_Config()), goals(LACAM_PREFIX_Config()), N(_N) {};
  // for testing
  LACAM_PREFIX_Instance(const std::string& map_filename,
           const std::vector<uint>& start_indexes,
           const std::vector<uint>& goal_indexes);
  // for MAPF benchmark
  LACAM_PREFIX_Instance(const std::string& scen_filename, const std::string& map_filename,
           const uint _N = 1);
  // random instance generation
  LACAM_PREFIX_Instance(const std::string& map_filename, std::mt19937* MT,
           const uint _N = 1);
  ~LACAM_PREFIX_Instance() {}

  // simple feasibility check of instance
  bool is_valid(const int verbose = 0) const;
};

// solution: a sequence of configurations
using LACAM_PREFIX_Solution = std::vector<LACAM_PREFIX_Config>;
std::ostream& operator<<(std::ostream& os, const LACAM_PREFIX_Solution& solution);

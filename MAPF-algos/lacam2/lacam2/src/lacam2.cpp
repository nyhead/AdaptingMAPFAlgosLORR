#include "../include/lacam2.hpp"

LACAM_PREFIX_Solution solve(const LACAM_PREFIX_Instance& ins, std::string& additional_info,
               const int verbose, const Deadline* deadline, std::mt19937* MT,
               const Objective objective, const float restart_rate)
{
  auto planner = Planner(&ins, deadline, MT, verbose, objective, restart_rate);
  return planner.solve(additional_info);
}

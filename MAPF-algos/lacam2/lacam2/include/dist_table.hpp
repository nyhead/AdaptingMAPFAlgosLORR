/*
 * distance table with lazy evaluation, using BFS
 */
#pragma once

#include "graph.hpp"
#include "instance.hpp"
#include "utils.hpp"

struct DistTable {
  const uint V_size;  // number of vertices
  std::vector<std::vector<uint> >
      table;          // distance table, index: agent-id & vertex-id
  std::vector<std::queue<LACAM_PREFIX_Vertex*> > OPEN;  // search queue

  inline uint get(uint i, uint v_id);      // agent, vertex-id
  uint get(uint i, LACAM_PREFIX_Vertex* v);             // agent, vertex

  DistTable(const LACAM_PREFIX_Instance& ins);
  DistTable(const LACAM_PREFIX_Instance* ins);

  void setup(const LACAM_PREFIX_Instance* ins);  // initialization
};

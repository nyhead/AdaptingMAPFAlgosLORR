/*
 * graph definition
 */
#pragma once
#include "utils.hpp"

struct LACAM_PREFIX_Vertex {
  const uint id;     // index for V in LACAM_PREFIX_Graph
  const uint index;  // index for U, width * y + x, in LACAM_PREFIX_Graph
  std::vector<LACAM_PREFIX_Vertex*> neighbor;

  LACAM_PREFIX_Vertex(uint _id, uint _index);
};
using Vertices = std::vector<LACAM_PREFIX_Vertex*>;
using LACAM_PREFIX_Config = std::vector<LACAM_PREFIX_Vertex*>;  // a set of locations for all agents

struct LACAM_PREFIX_Graph {
  Vertices V;                          // without nullptr
  Vertices U;                          // with nullptr
  uint width;                          // grid width
  uint height;                         // grid height
  LACAM_PREFIX_Graph();
  LACAM_PREFIX_Graph(const std::vector<int>& map, int width, int height);
  LACAM_PREFIX_Graph(const std::string& filename);  // taking map filename
  ~LACAM_PREFIX_Graph();

  uint size() const;  // the number of vertices
};

bool is_same_config(
    const LACAM_PREFIX_Config& C1,
    const LACAM_PREFIX_Config& C2);  // check equivalence of two configurations

// hash function of configuration
// c.f.
// https://stackoverflow.com/questions/10405030/c-unordered-map-fail-when-used-with-a-vector-as-key
struct ConfigHasher {
  uint operator()(const LACAM_PREFIX_Config& C) const;
};

std::ostream& operator<<(std::ostream& os, const LACAM_PREFIX_Vertex* v);
std::ostream& operator<<(std::ostream& os, const LACAM_PREFIX_Config& config);

#pragma once

#include <iostream>
#include <vector>
#include <random>
#include <algorithm>
#include <unordered_map>
#include "lns2_node.h"

using LNS2_PREFIX_Nodes = std::vector<LNS2_PREFIX_Node*>;
using LNS2_PREFIX_Paths = std::vector<LNS2_PREFIX_Nodes>;

struct KnownPath {
  LNS2_PREFIX_Node* s;
  LNS2_PREFIX_Node* g;
  LNS2_PREFIX_Nodes path;
};

struct AN {  // Astar LNS2_PREFIX_Node
  LNS2_PREFIX_Node* v;
  int g;
  int f;
  AN* p;
};

struct Fib_AN { // AN for Fibonacci heap
  Fib_AN(AN* _node): node(_node) {}
  AN* node;

  bool operator<(const Fib_AN& other) const {
    if (node->f != other.node->f) {
      return node->f > other.node->f;
    } else {
      return node->g < other.node->g;
    }
  }
};

class LNS2_PREFIX_Graph {
private:
  // digraph or not
  bool directed;

  // register path or not
  bool regFlg;

protected:
  // nodes
  LNS2_PREFIX_Nodes nodes;

  // cache of searched path
  std::unordered_map<std::string, KnownPath*> knownPaths;

  // random generator
  std::mt19937* MT;

  // start and goals
  LNS2_PREFIX_Nodes starts;
  LNS2_PREFIX_Nodes goals;

  void init();
  LNS2_PREFIX_Nodes getPath(LNS2_PREFIX_Node* s, LNS2_PREFIX_Node* g, int (*dist)(LNS2_PREFIX_Node*, LNS2_PREFIX_Node*));
  LNS2_PREFIX_Nodes getPath(LNS2_PREFIX_Node* s, LNS2_PREFIX_Node* g, LNS2_PREFIX_Nodes &prohibitedNodes,
                int (*dist)(LNS2_PREFIX_Node*, LNS2_PREFIX_Node*));
  std::string getKey(LNS2_PREFIX_Node* s, LNS2_PREFIX_Node* g);
  void registerPath(const LNS2_PREFIX_Nodes &path);

public:
  LNS2_PREFIX_Graph();
  LNS2_PREFIX_Graph(std::mt19937* _MT);
  ~LNS2_PREFIX_Graph();

  LNS2_PREFIX_Node* getNode(int id);
  bool existNode(int id);
  LNS2_PREFIX_Node* getNode(int x, int y);
  LNS2_PREFIX_Nodes getNodes() { return nodes; }
  int getNodesNum() { return nodes.size(); }
  int getNodeIndex(LNS2_PREFIX_Node* v);
  LNS2_PREFIX_Node* getNodeFromIndex(int i) { return nodes[i]; }

  LNS2_PREFIX_Nodes neighbor(LNS2_PREFIX_Node* v);
  LNS2_PREFIX_Nodes neighbor(int id);

  // implemented in LNS2_PREFIX_Grid class
  virtual int getW() { return 0; };
  virtual int getH() { return 0; };

  // for Digraph
  void setDirected(bool _directed) { directed = _directed; }
  bool isDirected() { return directed; }

  // register path or not
  void setRegFlg(bool flg) { regFlg = flg; }

  // typical exampl: manhattan distance
  virtual int dist(LNS2_PREFIX_Node* v1, LNS2_PREFIX_Node* v2) { return 0; }
  virtual LNS2_PREFIX_Nodes getPath(LNS2_PREFIX_Node* s, LNS2_PREFIX_Node* g) { return {}; }
  virtual LNS2_PREFIX_Nodes getPath(LNS2_PREFIX_Node* s, LNS2_PREFIX_Node* g, LNS2_PREFIX_Nodes &prohibitedNodes);

  virtual LNS2_PREFIX_Paths getRandomStartGoal(int num);
  // for iterative LNS2_PREFIX_MAPF
  virtual LNS2_PREFIX_Node* getNewGoal(LNS2_PREFIX_Node* v) { return v; }

  // for pickup and delivery
  virtual LNS2_PREFIX_Nodes getPickup() { return {}; }
  virtual LNS2_PREFIX_Nodes getDelivery() { return {}; }
  virtual LNS2_PREFIX_Nodes getEndpoints() { return {}; }
  virtual LNS2_PREFIX_Nodes getAllSpecialPoints() { return {}; }

  // for iECBS
  virtual std::string getMapName() { return ""; }

  virtual std::string logStr() { return ""; };
};

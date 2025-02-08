#pragma once

#include <vector>
#include "lns2_node.h"


class LNS2_PREFIX_Task {
private:
  std::vector<LNS2_PREFIX_Node*> G_OPEN;   // remained nodes
  std::vector<LNS2_PREFIX_Node*> G_CLOSE;  // finished nodes

  const int id;
  static int cntId;  // for uuid

  int startTime;  // timestep
  int endTime;

public:
  LNS2_PREFIX_Task();
  LNS2_PREFIX_Task(LNS2_PREFIX_Node* v);
  LNS2_PREFIX_Task(std::vector<LNS2_PREFIX_Node*> nodes);
  LNS2_PREFIX_Task(int t);
  LNS2_PREFIX_Task(LNS2_PREFIX_Node* v, int t);
  ~LNS2_PREFIX_Task();

  int getId() { return id; }

  std::vector<LNS2_PREFIX_Node*> getG() { return G_OPEN; }
  void setG(std::vector<LNS2_PREFIX_Node*> g) { G_OPEN = g; }

  void addNode(LNS2_PREFIX_Node* v) { G_OPEN.push_back(v); }

  LNS2_PREFIX_Node* getNext(LNS2_PREFIX_Node* v);

  void update(LNS2_PREFIX_Node* v);

  bool completed();
  void setEndTime(int t);

  std::string logStr();
};

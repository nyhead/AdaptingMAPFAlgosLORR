#pragma once

#include "lns2_vec2f.h"
#include <iostream>
#include <vector>


class LNS2_PREFIX_Node {
private:
  const int id;
  const int index;
  std::vector<LNS2_PREFIX_Node*> neighbor;
  LNS2_PREFIX_Vec2f pos;

  static int cntIndex;

public:
  LNS2_PREFIX_Node();
  LNS2_PREFIX_Node(int _id);
  ~LNS2_PREFIX_Node() {};

  std::vector<LNS2_PREFIX_Node*> getNeighbor() { return neighbor; }
  void setNeighbor(std::vector<LNS2_PREFIX_Node*> nodes) { neighbor = nodes; }

  int getId() { return id; }
  int getIndex() { return index; }

  LNS2_PREFIX_Vec2f getPos() { return pos; }
  void  setPos(LNS2_PREFIX_Vec2f _pos) { pos = _pos; }
  void  setPos(int x, int y) { pos = LNS2_PREFIX_Vec2f(x, y); }

  bool operator==(LNS2_PREFIX_Node* v) const { return v->getId() == id; };
  bool operator!=(LNS2_PREFIX_Node* v) const { return v->getId() != id; };
  bool operator==(LNS2_PREFIX_Node& v) const { return v.getId() == id; };
  bool operator!=(LNS2_PREFIX_Node& v) const { return v.getId() != id; };
};

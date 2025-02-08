#pragma once

#include <iostream>

#include "lns2_graph.h"


class LNS2_PREFIX_Grid : public LNS2_PREFIX_Graph {
protected:
  int w;
  int h;
  void setSize(int _w, int _h);

public:
  LNS2_PREFIX_Grid();
  LNS2_PREFIX_Grid(std::mt19937* _MT);
  ~LNS2_PREFIX_Grid();

  int getW() { return w; }
  int getH() { return h; }

  static int manhattanDist(LNS2_PREFIX_Node* v, LNS2_PREFIX_Node* u);

  LNS2_PREFIX_Nodes getPath(LNS2_PREFIX_Node* s, LNS2_PREFIX_Node* g);
  LNS2_PREFIX_Nodes getPath(LNS2_PREFIX_Node* s, LNS2_PREFIX_Node* g, LNS2_PREFIX_Nodes &prohibitedNodes);
  LNS2_PREFIX_Nodes getPath(int s, int g);

  int dist(LNS2_PREFIX_Node* v1, LNS2_PREFIX_Node* v2) { return manhattanDist(v1, v2); }

  virtual std::string logStr();
};

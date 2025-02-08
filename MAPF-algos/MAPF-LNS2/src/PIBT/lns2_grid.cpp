/*
 * LNS2_PREFIX_Grid.cpp
 *
 * Purpose: LNS2_PREFIX_Grid
 * Created by: Keisuke Okumura <okumura.k@coord.c.titech.ac.jp>
 */

#include "lns2_grid.h"


LNS2_PREFIX_Grid::LNS2_PREFIX_Grid(std::mt19937* _MT) : LNS2_PREFIX_Graph(_MT) {}
LNS2_PREFIX_Grid::LNS2_PREFIX_Grid() {};
LNS2_PREFIX_Grid::~LNS2_PREFIX_Grid() {}

void LNS2_PREFIX_Grid::setSize(int _w, int _h) {
  w = _w;
  h = _h;
}

int LNS2_PREFIX_Grid::manhattanDist(LNS2_PREFIX_Node* v, LNS2_PREFIX_Node* u) {
  LNS2_PREFIX_Vec2f vPos = v->getPos();
  LNS2_PREFIX_Vec2f uPos = u->getPos();
  return (int)(std::abs((int)(vPos.x - uPos.x))
               + std::abs((int)(vPos.y - uPos.y)));
}

LNS2_PREFIX_Nodes LNS2_PREFIX_Grid::getPath(LNS2_PREFIX_Node* s, LNS2_PREFIX_Node* g) {
  LNS2_PREFIX_Nodes nodes = {};
  return LNS2_PREFIX_Graph::getPath(s, g, nodes, manhattanDist);
}

LNS2_PREFIX_Nodes LNS2_PREFIX_Grid::getPath(LNS2_PREFIX_Node* s, LNS2_PREFIX_Node* g, LNS2_PREFIX_Nodes &prohibitedNodes) {
  return LNS2_PREFIX_Graph::getPath(s, g, prohibitedNodes, manhattanDist);
}

LNS2_PREFIX_Nodes LNS2_PREFIX_Grid::getPath(int s, int g) {
  return getPath(getNode(s), getNode(g));
}

std::string LNS2_PREFIX_Grid::logStr() {
  std::string str;
  str += "[graph] width:" + std::to_string(getW()) + "\n";
  str += "[graph] height:" + std::to_string(getH()) + "\n";
  return str;
}

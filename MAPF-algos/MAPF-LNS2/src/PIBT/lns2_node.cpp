/*
 * node.cpp
 *
 * Purpose: LNS2_PREFIX_Node
 * Created by: Keisuke Okumura <okumura.k@coord.c.titech.ac.jp>
 */


#include "lns2_node.h"

int LNS2_PREFIX_Node::cntIndex = 0;

LNS2_PREFIX_Node::LNS2_PREFIX_Node(int _id) : id(_id), index(cntIndex) {
  ++cntIndex;
  pos = LNS2_PREFIX_Vec2f(0, 0);
}

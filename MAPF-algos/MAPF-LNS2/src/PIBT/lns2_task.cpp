/*
 * task.cpp
 *
 * Purpose: LNS2_PREFIX_Task
 * Created by: Keisuke Okumura <okumura.k@coord.c.titech.ac.jp>
 */

#include "lns2_task.h"
#include "lns2_util.h"


int LNS2_PREFIX_Task::cntId = 0;


LNS2_PREFIX_Task::LNS2_PREFIX_Task() : id(cntId) {
  ++cntId;
  startTime = 0;
  endTime = 0;
}

LNS2_PREFIX_Task::LNS2_PREFIX_Task(LNS2_PREFIX_Node* v) : id(cntId) {
  ++cntId;
  startTime = 0;
  endTime = 0;
  G_OPEN.push_back(v);
}

LNS2_PREFIX_Task::LNS2_PREFIX_Task(int t) : id(cntId) {  // for mapd
  ++cntId;
  startTime = t;
  endTime = 0;
}

LNS2_PREFIX_Task::LNS2_PREFIX_Task(LNS2_PREFIX_Node* v, int t) : id(cntId) {
  ++cntId;
  startTime = t;
  endTime = 0;
  G_OPEN.push_back(v);
}

LNS2_PREFIX_Task::LNS2_PREFIX_Task(std::vector<LNS2_PREFIX_Node*> nodes) : id(cntId) {
  ++cntId;
  for (auto v : nodes) G_OPEN.push_back(v);
}

LNS2_PREFIX_Task::~LNS2_PREFIX_Task() {
  G_OPEN.clear();
  G_CLOSE.clear();
}

void LNS2_PREFIX_Task::update(LNS2_PREFIX_Node* g) {
  openToClose(g, G_OPEN, G_CLOSE);
}

bool LNS2_PREFIX_Task::completed() {
  return G_OPEN.empty();
}

void LNS2_PREFIX_Task::setEndTime(int t) {
  endTime = t;
}

LNS2_PREFIX_Node* LNS2_PREFIX_Task::getNext(LNS2_PREFIX_Node* g) {
  auto itr = G_OPEN.begin();
  while (*itr != g || itr != G_OPEN.end()) ++itr;
  if (itr == G_OPEN.end()) return nullptr;
  ++itr;
  if (itr == G_OPEN.end()) return nullptr;
  return *itr;
}

std::string LNS2_PREFIX_Task::logStr() {
  std::string str;
  str += "[task] ";
  str += "id:" + std::to_string(id);
  str += ",start:" + std::to_string(startTime);
  str += ",end:" + std::to_string(endTime);
  str += ",service time:" + std::to_string(endTime - startTime);
  str += ",nodes:";
  for (auto v : G_CLOSE) str += std::to_string(v->getId()) + ",";
  str += "\n";
  return str;
}

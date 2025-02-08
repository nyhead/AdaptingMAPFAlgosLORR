/*
 * agent.cpp
 *
 * Purpose: LNS2_PREFIX_Agent
 * Created by: Keisuke Okumura <okumura.k@coord.c.titech.ac.jp>
 */


#include "lns2_pibt_agent.h"
#include "lns2_util.h"

int LNS2_PREFIX_PIBT_Agent::cntId = 0;

LNS2_PREFIX_PIBT_Agent::LNS2_PREFIX_PIBT_Agent() : id(cntId) {
    ++cntId;
    g = nullptr;
    tau = nullptr;
    updated = false;
    beforeNode = nullptr;
}

LNS2_PREFIX_PIBT_Agent::LNS2_PREFIX_PIBT_Agent(LNS2_PREFIX_Node* _v) : id(cntId) {
    ++cntId;
    g = nullptr;
    tau = nullptr;
    v = nullptr;
    setNode(_v);
    updated = false;
}

LNS2_PREFIX_PIBT_Agent::~LNS2_PREFIX_PIBT_Agent() {
    for (auto s : hist) delete s;
    hist.clear();
}

void LNS2_PREFIX_PIBT_Agent::setNode(LNS2_PREFIX_Node* _v) {
    // error check
    if (v != nullptr) {
        auto neigh = v->getNeighbor();
        if (!(_v == v || inArray(_v, neigh))) {
            std::cout << "error@LNS2_PREFIX_Agent, set invalid node, from "
                      << v->getId() << " to " << _v->getId() << std::endl;
            std::exit(1);
        }
    }

    beforeNode = v;
    v = _v;
}

void LNS2_PREFIX_PIBT_Agent::updateHist() {
    AgentStatus* s = new AgentStatus;
    s->v = v;
    if (hasGoal()) {
        s->g = g;
    } else {
        s->g = nullptr;
    }
    if (hasTask()) {
        s->tau = tau;
    } else {
        s->tau = nullptr;
    }
    hist.push_back(s);
}

void LNS2_PREFIX_PIBT_Agent::releaseTask() {
    g = nullptr;
    tau = nullptr;
}

void LNS2_PREFIX_PIBT_Agent::releaseTaskOnly() {
    tau = nullptr;
}

void LNS2_PREFIX_PIBT_Agent::releaseGoalOnly() {
    g = nullptr;
}

std::string LNS2_PREFIX_PIBT_Agent::logStr() {
    std::string str, strPath, strGoal;
    str += "[agent] ";
    str += "id:" + std::to_string(id) + "\n";
    strPath = "path:";
    strGoal = "goal:";
    for (auto s : hist) {
        strPath += std::to_string(s->v->getId()) + ",";
        if (s->g != nullptr) {
            strGoal += std::to_string(s->g->getId()) + ",";
        } else {
            strGoal += "*,";
        }
    }
    str += strPath + "\n";
    str += strGoal + "\n";
    return str;
}

#pragma once

#include "lns2_node.h"
#include "lns2_task.h"

// history of agent
struct AgentStatus {
    LNS2_PREFIX_Node* v;
    LNS2_PREFIX_Node* g;
    LNS2_PREFIX_Task* tau;
};

class LNS2_PREFIX_PIBT_Agent {
private:
    int id;
    static int cntId;  // for uuid
    LNS2_PREFIX_Node* v;           // current node
    LNS2_PREFIX_Node* g;           // current goal
    LNS2_PREFIX_Task* tau;         // task
    std::vector<AgentStatus*> hist;  // agent history

    bool updated;      // whether goal is updated or not
    LNS2_PREFIX_Node* beforeNode;  // previous location node, auto updated

public:
    LNS2_PREFIX_PIBT_Agent();
    LNS2_PREFIX_PIBT_Agent(LNS2_PREFIX_Node* v);  // initial location
    ~LNS2_PREFIX_PIBT_Agent();

    int getId() { return id; }

    void setTask(LNS2_PREFIX_Task* _t) { tau = _t; }
    LNS2_PREFIX_Task* getTask() { return tau; }
    bool hasTask() { return !(tau == nullptr); }

    void releaseTask();
    void releaseTaskOnly();
    void releaseGoalOnly();

    void setGoal(LNS2_PREFIX_Node* _g) { g = _g; }
    LNS2_PREFIX_Node* getGoal() { return g; }
    bool hasGoal() { return !(g == nullptr); }

    LNS2_PREFIX_Node* getNode() { return v; }
    void setNode(LNS2_PREFIX_Node* _v);
    LNS2_PREFIX_Node* getBeforeNode() { return beforeNode; }
    void setBeforeNode(LNS2_PREFIX_Node* _v) { beforeNode = _v; }

    void goalUpdated(bool flg) { updated = flg; }
    bool isUpdated() { return updated; }

    void updateHist();
    std::vector<AgentStatus*> getHist() { return hist; }

    std::string logStr();

    bool operator==(LNS2_PREFIX_PIBT_Agent* a) const { return a->getId() == id; };
    bool operator!=(LNS2_PREFIX_PIBT_Agent* a) const { return a->getId() != id; };
    bool operator==(LNS2_PREFIX_PIBT_Agent& a) const { return a.getId() == id; };
    bool operator!=(LNS2_PREFIX_PIBT_Agent& a) const { return a.getId() != id; };
};

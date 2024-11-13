#include <iostream>
#include <vector>
#include <queue>
#include <unordered_map>
#include <set>

// Definitions for Robot Actions
enum class Action { WAIT, MOVE, ATTACH, DETACH, YIELD };

// Structure representing an action in the dependency graph
struct ActionNode {
    int robotID;
    Action action;
    int location;
    std::set<ActionNode*> dependencies;
    bool finished = false;
};

// Action Dependency Graph Class
class ActionDependencyGraph {
public:
    void addAction(int robotID, Action action, int location) {
        ActionNode* node = new ActionNode{robotID, action, location};
        nodes.push_back(node);
        actionMap[robotID].push_back(node);
    }

    void addDependency(ActionNode* from, ActionNode* to) {
        to->dependencies.insert(from);
    }

    void executeActions() {
        std::queue<ActionNode*> readyQueue;

        // Initialize readyQueue with nodes having no dependencies
        for (auto& node : nodes) {
            if (node->dependencies.empty()) {
                readyQueue.push(node);
            }
        }

        while (!readyQueue.empty()) {
            ActionNode* current = readyQueue.front();
            readyQueue.pop();

            executeAction(current);
            current->finished = true;

            // Check dependent nodes
            for (auto& node : nodes) {
                if (!node->finished && node->dependencies.count(current)) {
                    node->dependencies.erase(current);
                    if (node->dependencies.empty()) {
                        readyQueue.push(node);
                    }
                }
            }
        }
    }

private:
    std::vector<ActionNode*> nodes;
    std::unordered_map<int, std::vector<ActionNode*>> actionMap;

    void executeAction(ActionNode* node) {
        // Simulate action execution
        std::cout << "Executing action for Robot " << node->robotID
                  << " at Location " << node->location << std::endl;
    }
};

// Example Usage
int main() {
    ActionDependencyGraph adg;

    // Adding actions for robots
    adg.addAction(1, Action::MOVE, 5);
    adg.addAction(2, Action::ATTACH, 10);
    adg.addAction(3, Action::YIELD, 15);

    // Adding dependencies
    adg.addDependency(adg.getNode(1, 5), adg.getNode(2, 10));
    adg.addDependency(adg.getNode(2, 10), adg.getNode(3, 15));

    // Execute actions based on dependencies
    adg.executeActions();

    return 0;
}

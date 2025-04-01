#pragma once
#include <utility>
#include <list>
#include <vector>
#include <memory>
#include <unordered_set>
#include <iostream>
#include <queue>
namespace ADG_namespace {
    enum class node_status { STAGED, ONGOING, COMPLETED };

    struct Node {
        int id = 0;
        int timestep = 0;
        node_status status = node_status::STAGED;

        std::pair<int, int> start;
        std::pair<int, int> goal;
        Action action;
        std::vector<std::shared_ptr<Node>> incoming_edges;
        std::vector<std::shared_ptr<Node>> edges; // Pointers to next nodes in the dependency graph
    };
    struct PairHash {
        std::size_t operator()(const std::pair<int, int>& p) const {
            return std::hash<int>()(p.first) ^ (std::hash<int>()(p.second) << 1);
        }
    };
    class ADG {
    public:
        ADG(int N) {
            past_locs = std::vector<int>(N, 0);
            plans.resize(N);
        }
        ADG(const std::vector<std::list<std::pair<int, int>>>& paths) {
            adJoin(paths);
        }

        void adJoin (const std::vector<std::list<std::pair<int, int>>>& paths, bool adjoin = false)  {
            // Step 1: Add ADG vertices and Type 1 dependencies
            size_t N = paths.size();
            if (!adjoin) {
                past_locs = std::vector<int>(N, 0);
                plans.resize(N);
            }

            for (size_t i = 0; i < N; ++i) {
                auto it = paths[i].begin();
                std::pair<int, int> p = *it;
                goals.push_back(paths[i].back());
                auto v = std::make_shared<Node>();
                v->id = i;
                v->start = p;
                v->status = node_status::STAGED;
                std::shared_ptr<Node> v_prev = nullptr;
                if (paths[i].size() == 1) {
                    v->goal = std::make_pair(p.first, p.second);
                    plans[i].push_back(v);
                    continue;
                }
                ++it; // Move to the next point in the path
                for (size_t k = 1; it != paths[i].end(); ++it, ++k) {
                    std::pair<int, int> p_k = *it;
                    v->goal = p_k;
                    plans[i].push_back(v);
                
                    if (v_prev) {
                        v_prev->edges.push_back(v); // Add Type 1 dependency
                    }
                    v_prev = v;

                    p = p_k;
                    v = std::make_shared<Node>();
                    v->id = i;
                    v->start = p;
                    v->status = node_status::STAGED;
                    v->timestep =  v_prev->timestep + 1;
                    v->incoming_edges.push_back(v_prev);
                }
            }

            // Map goal coordinates to a vector of nodes that have that goal.
            std::unordered_map<std::pair<int, int>, std::vector<std::shared_ptr<Node>>, PairHash> goalMap;
            for (size_t j = 0; j < N; ++j) {
                for (auto& node : plans[j]) {
                    goalMap[node->goal].push_back(node);
                }
            }
            for (auto& entry : goalMap) {
                std::sort(entry.second.begin(), entry.second.end(),
                    [](const std::shared_ptr<Node>& a, const std::shared_ptr<Node>& b) {
                        return a->timestep < b->timestep;
                    });
            }

            // Step 2: Add Type 2 dependencies
            for (size_t i = 0; i < N; ++i) {
                for (auto& node_i : plans[i]) {
                 
                    auto it = goalMap.find(node_i->start);
                    if (it != goalMap.end()) {
                        for (auto& node_j : it->second) {
                           
                            if (node_i->timestep <= node_j->timestep && node_i->id != node_j->id) {
                                node_j->incoming_edges.push_back(node_i);
                                break;
                                if (!createsCycle(node_j, node_i)) { // look into circular ddependencies
                                }
                                // node_j->incoming_edges.push_back(node_i);
                               
                            }
                        }
                    }
                }
            }

            // for (size_t i = 0; i < N; ++i) {
            //     for (size_t k = 0; k < plans[i].size(); ++k) {
            //         for (size_t j = 0; j < N; ++j) {
            //             if (i != j) {
            //                 for (size_t l = 0; l < plans[j].size(); ++l) {

            //                     if (plans[i][k]->start == plans[j][l]->goal &&
            //                         plans[i][k]->timestep <= plans[j][l]->timestep) {
            //                             plans[i][k]->edges.push_back(plans[j][l]);
            //                             plans[j][l]->incoming_edges.push_back(plans[i][k]);
            //                         break;
            //                     }
            //                 }
            //             }
            //         }
            //     }
            // }  
        }

        void print() {
            for (const auto& plan : plans) {
                for (const auto& n: plan) {
                    std::cout << '(' << n->id << ' ' << n->timestep 
                    << ", (" << n->start.first << "," << n->start.second << "), (" << n->goal.first << "," << n->goal.second << ")), ";
                }
                std::cout << std::endl;

            }

            for (const auto& plan : plans) {
                for (const auto& n: plan) {
                    std::cout  << "incoming edges: ";
                    for (const auto& edge: n->incoming_edges) {
                    std::cout << '(' << edge->id << ' '  << edge->timestep 
                    << ", (" << edge->start.first << "," << edge->start.second << "), (" << edge->goal.first << "," << edge->goal.second << ")) ";

                    }
                    std::cout << "| (" << n->id << ' ' << n->timestep 
                    << ", (" << n->start.first << "," << n->start.second << "), (" << n->goal.first << "," << n->goal.second << "))| ";

                    std::cout  << "edges: ";
                    for (const auto& edge: n->edges) {
                    std::cout << '(' << edge->id << ' '  << edge->timestep 
                    << ", (" << edge->start.first << "," << edge->start.second << "), (" << edge->goal.first << "," << edge->goal.second << ")) ";

                    }

                    std::cout << std::endl;
                }
                std::cout << std::endl;

            }
        }

        // Overload the subscript operator to access plans
        std::vector<std::shared_ptr<Node>>& operator[](size_t index) {
            return plans[index];
        }

        // Const version of the subscript operator
        const std::vector<std::shared_ptr<Node>>& operator[](size_t index) const {
            return plans[index];
        }

        void clear() {
            plans.clear();
            visited.clear();
        }

        std::queue<std::shared_ptr<Node>> computeDesiredSet() {
            std::vector<int> start;

            std::queue<std::shared_ptr<Node>> desired;
            for (int i = 0; i < plans.size(); i++) {
                int c = lookahead;
                std::shared_ptr<Node> selected = nullptr;
                for (int j = past_locs[i]; j < plans[i].size(); j++) {
                    if (--c == 0) {
                    selected = plans[i][j];
                    break;
                    }
                }

                if (!selected && !plans[i].empty())
                    selected = plans[i].back();

                if (selected)
                    desired.push(selected);
            }
            return desired;
        }

        void computeCommitCut() {
            auto desired = computeDesiredSet();
            // std::vector<std::shared_ptr<Node>> commit_cut; 
            std::unordered_set<std::shared_ptr<Node>> reachable;
            

            while (!desired.empty()) {
                auto p = desired.front();
                desired.pop();
                if (reachable.insert(p).second) { // if the element was inserted                    
                    for (auto u : p->incoming_edges) {
                        desired.push(u);
                    }
                }
                
            }

            for (int j = 0; j < plans.size(); j++) {
                std::shared_ptr<Node> latest = nullptr;
                for (const auto& p: reachable) {
                    // std::cout << "reachable id " << p->id << std::endl;
                    if (p->id != j) continue;
                    if (!latest || p->timestep > latest->timestep) { 
                        latest = p;
                    }

                }
                // if (latest)
                commit_cut.push_back(latest);
                
            }
        }


        bool is_finished = false;
        std::vector<int> past_locs;
        std::vector<std::pair<int,int>> goals;
        int lookahead = 1;
        std::vector<std::shared_ptr<Node>> commit_cut;
        
    private:
        std::vector<std::vector<std::shared_ptr<Node>>> plans;
        std::unordered_set<std::shared_ptr<Node>> visited;
        bool createsCycle(const std::shared_ptr<Node>& from, const std::shared_ptr<Node>& to) {

            return hasPath(to, from, visited);
        }

        // Recursive function to check if there is a path from 'current' to 'target'
        bool hasPath(const std::shared_ptr<Node>& current, const std::shared_ptr<Node>& target, std::unordered_set<std::shared_ptr<Node>>& visited) {
            if (current == target) {
                return true;
            }

            if (visited.find(current) != visited.end()) {
                return false;
            }

            visited.insert(current);
            for (const auto& neighbor : current->edges) {
                if (hasPath(neighbor, target, visited)) {
                    return true;
                }
            }

            return false;
        }
    };

    class TransformedPaths {
        public: 
            int cutoff;
            bool is_finished = false;
            int idx = 0;
            std::vector<std::vector<Node>> paths;
            TransformedPaths(int N) {paths.resize(N);}
            void fillActionsColumnAt(int c_idx, std::vector<Action>& actions) {
                assert (paths.size() > 0);
                assert (c_idx < paths[0].size());

                for (int i = 0; i < paths.size(); i ++) {
                    actions[i] = paths[i][c_idx].action;
                }
            }
    };
}
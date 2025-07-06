#pragma once
#include <utility>
#include <list>
#include <vector>
#include <memory>
#include <unordered_set>
#include <iostream>
#include <queue>
#include <fstream>
#include <algorithm>
namespace ADG_namespace {
    enum class node_status { STAGED, ONGOING, COMPLETED };

    struct Node {
        int id = 0;
        int timestep = 0;
        node_status status = node_status::STAGED;

        std::pair<int, int> start;
        std::pair<int, int> goal;
        Action action;
        std::vector<std::weak_ptr<Node>> incoming_edges;
        std::vector<std::weak_ptr<Node>> edges; // Pointers to next nodes in the dependency graph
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
            ofstream ADGFile("adg.txt");
            ADGFile << "";
            ADGFile.close();
            adJoin(paths);
        }

        void adJoin (const std::vector<std::list<std::pair<int, int>>>& paths, bool adjoin = false, int curr_timestep = 0)  {
            // Step 1: Add ADG vertices and Type 1 dependencies
            int N = paths.size();
            int max_timestep = INT_MIN;
            if (!adjoin) {
                past_locs = std::vector<int>(N, 0);
                plans.resize(N);
            }
            if (adjoin) {
                for (int i = 0; i < N; ++i) {
                    if (max_timestep < plans[i].back()->timestep) {
                        max_timestep = plans[i].back()->timestep;
                    }
                }
            }
                for (int i = 0; i < N; ++i) {
                    auto it = paths[i].begin();
                    std::pair<int, int> p = *it;
                    // goals.push_back(paths[i].back());
                    auto v = std::make_shared<Node>();
                    v->id = i;
                    v->start = p;
                    v->status = node_status::STAGED;
                    if (adjoin) {
                            // Check if commit_cut is properly sized and the weak_ptr is valid
                            if (i < commit_cut.size()) {
                                if (auto cmt_n = commit_cut[i].lock()) {
                                    // std::cout << "i is " << i << std::endl; 
                                    v->timestep = (max_timestep + 1);
                                    cmt_n->edges.push_back(v);
                                    v->incoming_edges.push_back(cmt_n);
                                } else {
                                    // std::cout << "ADG Warning: commit_cut[" << i << "] is expired or null, using default timestep" << std::endl;
                                    v->timestep =(max_timestep + 1);
                                    past_locs[i] = 0;
                                    plans[i].clear();
                                }
                            } else {
                                // std::cout << "ADG Warning: commit_cut index " << i << " out of range (size: " << commit_cut.size() << ")" << std::endl;
                                v->timestep = (max_timestep + 1);
                                past_locs[i] = 0;
                                plans[i].clear();
                            }
                        }
                        std::shared_ptr<Node> v_prev = nullptr;
                        if (paths[i].size() == 1) {
                            v->goal = std::make_pair(p.first, p.second);
                            plans[i].push_back(v);
                            continue;
                        }
                        ++it; // Move to the next point in the path
                        for (int k = 1; it != paths[i].end(); ++it, ++k) {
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
                            v->timestep = v_prev->timestep + 1;
                            v->status = node_status::STAGED;
                            v->incoming_edges.push_back(v_prev);
                        }
                    }
          

            // Map goal coordinates to a vector of nodes that have that goal.
            std::unordered_map<std::pair<int, int>, std::vector<std::shared_ptr<Node>>, PairHash> goalMap;
            for (size_t j = 0; j < N; ++j) {
                for (auto& node : plans[j]) {
                    if (node->status != node_status::COMPLETED)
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
                    if (node_i->status == node_status::COMPLETED) continue;
                    auto it = goalMap.find(node_i->start);
                    if (it != goalMap.end()) {
                        for (auto& node_j : it->second) {
                            
                            if (node_i->timestep <= node_j->timestep && node_i->id != node_j->id) {
                                node_j->incoming_edges.push_back(node_i);
                                break;                     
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
            //                         plans[i][k]->timestep <= plans[j][l]->timestep && (plans[i][k]->status != node_status::COMPLETED && plans[j][l]->status!= node_status::COMPLETED)) {
            //                             // plans[i][k]->edges.push_back(plans[j][l]);
            //                             plans[j][l]->incoming_edges.push_back(plans[i][k]);
            //                         break;
            //                     }
            //                 }
            //             }
            //         }
            //     }
            // }  

            
        }
        void removeFinishedNodes() {
            // for each agent's plan, remove completed nodes
            for (auto &plan : plans) {
                while (!plan.empty() && plan.front()->status == node_status::COMPLETED) {
                    plan.erase(plan.begin());
                }
            }
            // setting idxs of agents to 0 since all completed nodes from the beginning are remove
            std::fill(past_locs.begin(), past_locs.end(), 0);
        }
        void pruneAfterCommitCut() {
            // For each agent's plan, find the commit cut node and keep only nodes up to that point
            for (size_t i = 0; i < plans.size(); ++i) {
                if (i < commit_cut.size() && commit_cut[i].lock() != nullptr) {
                    // Find the commit cut node in the plan
                    if (auto cmmt_n = commit_cut[i].lock()) {
                        auto it = std::find(plans[i].begin(), plans[i].end(), cmmt_n);
                        if (it != plans[i].end()) {
                            // Resize the plan so that nodes after the commit cut are removed
                            int newLen = std::distance(plans[i].begin(), it) + 1;
                            plans[i].resize(newLen);
                        }
                    }
                }
            }

            for (auto& plan : plans) {
                for (auto& n : plan) {
                    n->incoming_edges.erase(
                        std::remove_if(n->incoming_edges.begin(),
                                    n->incoming_edges.end(),
                                    [](const std::weak_ptr<Node>& w){
                                        return w.expired();
                                    }),
                        n->incoming_edges.end());
                }
            }
  
            // std::fill(past_locs.begin(), past_locs.end(), 0);
        }
        

        void print() {
            // Document the ADG structure for debugging
            ofstream ADGFile("adg.txt", ofstream::app);
            ADGFile << "NEW_ADG" << std::endl;
            auto statusToString = [](node_status s) {
                switch (s) {
                    case node_status::STAGED:
                        return "S";
                        break;
                    case node_status::ONGOING:
                        return "O";
                        break;
                    case node_status::COMPLETED:
                        return "C";
                        break;
                };
                
            };
            auto printNode = [s = statusToString, &ADGFile](const std::shared_ptr<Node>& n, std::string ending) {
                ADGFile << '(' << n->id << ' ' << n->timestep 
                << "/ (" << n->start.first << "," << n->start.second << ")/ (" << n->goal.first << "," << n->goal.second << ")/" << s(n->status) << ")";
                ADGFile<<ending;
            };

            for (const auto& plan : plans) {
                for (const auto& n: plan) {
                    ADGFile  << "incoming edges: ";
                    for (const auto& e: n->incoming_edges) {
                        if (auto edge = e.lock()) {
                            printNode(edge, "-");
                        }
                    }
                    ADGFile << "|";
                    printNode(n, "| ");

                    ADGFile  << "edges: ";
                    for (const auto& e: n->edges) {
                        if (auto edge = e.lock()) {
                            printNode(edge, " ");
                        }
                    }

                    ADGFile << std::endl;
                }
                ADGFile << std::endl;

            }

            ADGFile.close();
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
        }

        // desired set is the subset of committed nodes
        std::queue<std::weak_ptr<Node>> computeDesiredSet() {

            std::queue<std::weak_ptr<Node>> desired;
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
                    desired.push(std::weak_ptr<Node>(selected));
            }
            return desired;
        }

        void computeCommitCut() {
            auto desired = computeDesiredSet();
            // std::cout << "Desired set size: " << desired.size() << std::endl;
            // std::cout << "Plans size: " << plans.size() << std::endl;
            for (int i = 0; i < plans.size(); i++) {
                // std::cout << "Agent " << i << " plan size: " << plans[i].size() << ", past_locs: " << past_locs[i] << std::endl;
            }
            // reachable set is the superset of committed nodes
            std::unordered_set<std::shared_ptr<Node>> reachable;
            // find all reachable nodes from the desired set by going backwars
            while (!desired.empty()) {
                std::weak_ptr<Node> w = desired.front();
                desired.pop();
                if (auto p = w.lock()) {
                    if (reachable.insert(p).second) { // if the element was inserted                    
                        for (auto i_e : p->incoming_edges) {
                            if (auto u = i_e.lock())
                                desired.push(u);
                        }
                    }
                }
                
            }
            commit_cut.clear();
            commit_cut.resize(plans.size());
            
            // std::cout << "Reachable set size: " << reachable.size() << std::endl;

            // selecting the node with max timestep (latest) to ensure new plan doesn't have dependencies to the old plan
            for (int j = 0; j < plans.size(); j++) {
                std::shared_ptr<Node> latest = nullptr;
                for (auto p: reachable) {
                    // // std::cout << "reachable id " << p->id << std::endl;
                    if (p->id != j) continue;
                    if (!latest || p->timestep >= latest->timestep) { 
                        latest = p;
                    }

                }
                if (!latest) {
                    if (!plans[j].empty()) {
                            latest = plans[j].back();
                            // std::cout << "Warning: No reachable node found for agent " << j << ", using last node in plan" << std::endl;
                        } else {
                            // std::cout << "Error: No plan exists for agent " << j << std::endl;
                            continue;
                    }
                }
                commit_cut[j] = std::weak_ptr<Node>(latest);
                // std::cout << "Agent " << j << " commit_cut set to node at timestep " << latest->timestep << std::endl;
            }
            // std::cout << "Final commit_cut size: " << commit_cut.size() << std::endl;
        }



        bool is_finished = false;
        std::vector<int> past_locs;
        std::vector<std::pair<int,int>> goals;
        int lookahead = 3;
        std::vector<std::weak_ptr<Node>> commit_cut;
        
        std::vector<std::vector<std::shared_ptr<Node>>> plans;
        private:
        

        bool checkCycle(const std::shared_ptr<Node>& a, const std::shared_ptr<Node>& b) {
            if (a->id == b->id && a->timestep == b->timestep)
                return true;
            
            for (auto e_w: a->incoming_edges) {
                if (auto e = e_w.lock()) {
                    if (checkCycle(e,b)) 
                        return true;
                }
            }
            
            return false;
        }
    };


}
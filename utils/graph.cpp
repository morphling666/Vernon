#include "graph.h"
#include <iostream>
#include <queue>
#include <unordered_set>
using namespace std;
using namespace Eigen;

namespace Vernon {

Graph::Graph() {}

void Graph::addEdge(const EdgeNode &node) {
    int out_node = node.out_node;
    int in_node = node.in_node;
    if (adjacent_table.find(out_node) == adjacent_table.end()) {
        EdgeNode *newEdge =
            new EdgeNode(node.out_node, node.in_node, node.cost);
        adjacent_table[out_node][in_node] = newEdge;
    } else {
        if (adjacent_table[out_node].find(in_node) ==
            adjacent_table[out_node].end()) {
            EdgeNode *newEdge =
                new EdgeNode(node.out_node, node.in_node, node.cost);
            adjacent_table[out_node][in_node] = newEdge;
        }
    }
}

void Graph::addVertex(int idx) {
    if (adjacent_table.find(idx) == adjacent_table.end()) {
        adjacent_table[idx] = std::unordered_map<int, EdgeNode *>();
        std::cout << "add vertex, edge number="<<adjacent_table[idx].size()<<std::endl;
    }
}

vector<EdgeNode *> *Graph::MST() {
    vector<EdgeNode *> *edge = new vector<EdgeNode *>();
    int id = adjacent_table.begin()->first;
    unordered_set<int> V_new;
    V_new.insert(id);
    int node_idx = id;
    priority_queue<EdgeNode, vector<EdgeNode>, greater<EdgeNode>> cost_queue;
    while (V_new.size() != adjacent_table.size()) {
        // cout<<node_idx<<endl;
        for (auto it = adjacent_table[node_idx].begin();
             it != adjacent_table[node_idx].end(); ++it) {
            if (V_new.find(it->first) == V_new.end()) {
                EdgeNode e = *it->second;
                cost_queue.push(e);
            }
            // cout<<"size="<<cost_queue.size()<<endl;
        }
        // EdgeNode minEdge = cost_queue.top();
        while (!cost_queue.empty() &&
               V_new.find(cost_queue.top().in_node) != V_new.end()) {
            cost_queue.pop();
        }
        if (cost_queue.size()) {
            EdgeNode minEdge = cost_queue.top();
            edge->emplace_back(new EdgeNode(minEdge));
            V_new.insert(minEdge.in_node);
            node_idx = minEdge.in_node;
        } else {
            for (auto it = adjacent_table.begin(); it != adjacent_table.end();
                 ++it) {
                if (V_new.find(it->first) == V_new.end()) {
                    node_idx = it->first;
                    break;
                }
            }
        }
    }
    for (int i = 0; i < edge->size(); ++i) {
        cout << edge->at(i)->in_node << "," << edge->at(i)->out_node
             << ",cost=" << edge->at(i)->cost << endl;
    }
    return edge;
}

std::unique_ptr<Graph> Graph::MST(int node_idx) {
    // cout<<node_idx<<endl;
    unique_ptr<Graph> g = make_unique<Graph>();
    unordered_set<int> V_new;
    V_new.insert(node_idx);
    priority_queue<EdgeNode, vector<EdgeNode>, greater<EdgeNode>> cost_queue;
    while (V_new.size() != adjacent_table.size()) {
        // cout<<node_idx<<endl;
        for (auto it = adjacent_table[node_idx].begin();
             it != adjacent_table[node_idx].end(); ++it) {
            if (V_new.find(it->first) == V_new.end()) {
                EdgeNode e = *it->second;
                cost_queue.push(e);
            }
            // cout<<"size="<<cost_queue.size()<<endl;
        }
        // EdgeNode minEdge = cost_queue.top();
        while (!cost_queue.empty() &&
               V_new.find(cost_queue.top().in_node) != V_new.end()) {
            cost_queue.pop();
        }
        if (cost_queue.size()) {
            EdgeNode minEdge = cost_queue.top();
            g->addEdge(minEdge);
            EdgeNode inverseEdge(minEdge.in_node, minEdge.out_node,
                                 minEdge.cost);
            g->addEdge(inverseEdge);
            V_new.insert(minEdge.in_node);
            node_idx = minEdge.in_node;
        } else {
            for (auto it = adjacent_table.begin(); it != adjacent_table.end();
                 ++it) {
                if (V_new.find(it->first) == V_new.end()) {
                    node_idx = it->first;
                    break;
                }
            }
        }
    }
    //    for(int i =0;i<edge->size();++i){
    //        cout<<edge->at(i)->in_node<<","<<edge->at(i)->out_node<<",cost="<<edge->at(i)->cost<<endl;
    //    }
    return g;
}

void Graph::updateCost(int u, int v, float cost) {
    adjacent_table[u][v]->cost = cost;
}

void Graph::deleteVertex(int v) {
    if (adjacent_table.find(v) != adjacent_table.end()) {
        for (auto it = adjacent_table[v].begin(); it != adjacent_table[v].end(); ++it) {
            delete it->second;
        }
        adjacent_table.erase(v);
    }
    for (auto it = adjacent_table.begin(); it != adjacent_table.end(); ++it) {
        int u = it->first;
        for (auto edge_it = it->second.begin(); edge_it != it->second.end();
             ++edge_it) {
            if (edge_it->first == v) {
                delete edge_it->second;
                adjacent_table[u].erase(v);
                break;
            }
        }
    }
}

void Graph::printGraph() {
    size_t size = 0;
    for (auto it = adjacent_table.begin(); it != adjacent_table.end(); ++it) {
        cout << it->first << ": ";
        size += it->second.size();
        for (auto edge_it = it->second.begin(); edge_it != it->second.end();
             ++edge_it) {
            assert(it->first == edge_it->second->out_node);
            assert(edge_it->second->out_node != edge_it->second->in_node);
            assert(adjacent_table.find(edge_it->second->in_node) !=
                   adjacent_table.end());
            cout << "(" << edge_it->second->in_node << ", "
                 << edge_it->second->cost << "), ";
        }
        cout << endl;
    }
    cout << "total edge size=" << size << endl;
}

void Graph::depthFirstTraverse(int idx, vector<Vector3f> &v,
                               vector<bool> &visited) {
    size_t n = v.size();
    visited[idx] = true;
    for (auto it = adjacent_table[idx].begin(); it != adjacent_table[idx].end();
         ++it) {
        if (!visited[it->first]) {
            if (v[idx].dot(v[it->first]) < 0) {
                // cout<<idx<<" "<<it->first<<endl;
                Vector3f neg = -v[it->first];
                v[it->first] = neg;
            }
            depthFirstTraverse(it->first, v, visited);
        }
    }
}

void Graph::EMST(vector<Vector3f> &points) {
    size_t n = points.size();
    unordered_set<int> V_new;
    int node_idx = 0;
    V_new.insert(node_idx);
    priority_queue<EdgeNode, vector<EdgeNode>, greater<EdgeNode>> cost_queue;
    while (V_new.size() != n) {
        // cout<<node_idx<<endl;
        for (size_t i = 0; i < n; ++i) {
            if (V_new.find(i) == V_new.end()) {
                float dist = (points[node_idx] - points[i]).lpNorm<1>();
                EdgeNode e(node_idx, i, dist);
                cost_queue.push(e);
            }
            // cout<<"size="<<cost_queue.size()<<endl;
        }
        // EdgeNode minEdge = cost_queue.top();
        while (!cost_queue.empty() &&
               V_new.find(cost_queue.top().in_node) != V_new.end()) {
            cost_queue.pop();
        }
        EdgeNode minEdge = cost_queue.top();
        addEdge(minEdge);
        EdgeNode inverseEdge(minEdge.in_node, minEdge.out_node, minEdge.cost);
        addEdge(inverseEdge);
        V_new.insert(minEdge.in_node);
        node_idx = minEdge.in_node;
    }
}

void Graph::verifycost() {
    for (auto it = adjacent_table.begin(); it != adjacent_table.end(); ++it) {
        for (auto edge_it = it->second.begin(); edge_it != it->second.end();
             ++edge_it) {
            float pos = adjacent_table[it->first][edge_it->first]->cost;
            float neg = adjacent_table[edge_it->first][it->first]->cost;
            if (pos != neg)
                cout << it->first << "," << edge_it->first << " | " << pos
                     << " " << neg << endl;
        }
    }
}

void Graph::deleteEdge(int u, int v) {
    if (adjacent_table.find(u) == adjacent_table.end())
        return;
    if (adjacent_table[u].find(v) == adjacent_table[u].end())
        return;
    EdgeNode *edge = adjacent_table[u][v];
    adjacent_table[u].erase(v);
    delete edge;
    if (!adjacent_table[u].size())
        adjacent_table.erase(u);
}

std::list<int> Graph::topologicalSort() {
    std::list<int> res;
    queue<int> q;
    int num = 0;
    int vertex_num = adjacent_table.size();
    unordered_map<int, int> in_degree;
    std::unordered_map<int, std::unordered_map<int, EdgeNode *>> tmp_table = adjacent_table;
    for (auto &u : adjacent_table) {
        in_degree[u.first] = 0;
    }
    for (auto &u : adjacent_table) {
        for (auto &v: u.second) {
            if (in_degree.find(v.first) == in_degree.end()){
                in_degree[v.first] = 1;
            } else {
                ++in_degree[v.first];
            }
        }
    }
    for (auto v: in_degree) {
        cout<<"id="<<v.first<<",degree="<<v.second<<endl;
    }
    for (auto v: in_degree) {
        if (v.second == 0) {
            q.push(v.first);
        }
    }
    while(!q.empty()) {
        int node_id = q.front();
        res.emplace_back(node_id);
        q.pop();
        for (auto &v: adjacent_table[node_id]) {
            --in_degree[v.first];
            if (in_degree[v.first] == 0)
                q.push(v.first);
        }
        adjacent_table[node_id].clear();
        ++num;
    }
    if (num < vertex_num) {
        for (auto &v: res) {
            in_degree.erase(v);
        }
        for (auto &v: in_degree)
            res.emplace_back(v.first);
    }
    adjacent_table = tmp_table;
    return res;
}

Graph::~Graph() {
    std::vector<pair<int, int>> edges;
    for (auto it = adjacent_table.begin(); it != adjacent_table.end(); ++it) {
        int u = it->first;
        for (auto edge_it = it->second.begin(); edge_it != it->second.end();
             ++edge_it) {
            int v = edge_it->first;
            edges.emplace_back(pair<int, int>(u, v));
        }
    }
    for(auto &edge: edges)
        deleteEdge(edge.first, edge.second);
}

}

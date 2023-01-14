#ifndef GRAPH_H
#define GRAPH_H

#include <eigen3/Eigen/Eigen>
#include <unordered_map>
#include <vector>

namespace Vernon {

struct EdgeNode {
    EdgeNode(int u, int v) {
        out_node = u;
        in_node = v;
        cost = 0.0f;
    }
    EdgeNode(int u, int v, float c) {
        out_node = u;
        in_node = v;
        cost = c;
    }
    EdgeNode(const EdgeNode &e) {
        out_node = e.out_node;
        in_node = e.in_node;
        cost = e.cost;
    }
    EdgeNode &operator=(const EdgeNode &e) {
        out_node = e.out_node;
        in_node = e.in_node;
        cost = e.cost;
        return *this;
    }
    bool operator>(const EdgeNode &e) const { return cost > e.cost; }
    bool operator<(const EdgeNode &e) const { return cost < e.cost; }
    float cost;
    int out_node;
    int in_node;
};

class Graph {
public:
    Graph();
    void EMST(std::vector<Eigen::Vector3f> &points);
    void addVertex(int idx);
    void addEdge(const EdgeNode &node);
    void deleteEdge(int u, int v);
    void deleteVertex(int v);
    void updateCost(int u, int v, float cost);
    std::vector<EdgeNode *> *MST();
    std::unique_ptr<Graph> MST(int node_idx);
    std::list<int> topologicalSort();
    void printGraph();
    void verifycost();
    void depthFirstTraverse(int idx, std::vector<Eigen::Vector3f> &v,
                            std::vector<bool> &visited);
    ~Graph();
    // private:
    // std::unordered_map<int, std::vector<EdgeNode *>> adjacent_table;
    std::unordered_map<int, std::unordered_map<int, EdgeNode *>> adjacent_table;
};

}

#endif // GRAPH_H

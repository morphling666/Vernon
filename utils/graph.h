#ifndef GRAPH_H
#define GRAPH_H

#include <eigen3/Eigen/Eigen>
#include <iostream>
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
    void depthFirstTraverse(int idx, std::vector<Eigen::Vector3f> &v, std::vector<bool> &visited);
    ~Graph();
    // private:
    // std::unordered_map<int, std::vector<EdgeNode *>> adjacent_table;
    std::unordered_map<int, std::unordered_map<int, EdgeNode *>> adjacent_table;
};

namespace Utils {

template <typename NodeType> struct GraphNode {
    GraphNode() {}
    GraphNode(const NodeType &id) : identifier(id), out_degree(0), in_degree(0) {}
    GraphNode(const GraphNode &node) = default;
    GraphNode &operator=(const GraphNode &node) = default;
    NodeType identifier;
    int out_degree;
    int in_degree;
};

template <typename NodeType, typename EdgeAttrType> struct GraphEdge {
    GraphEdge() {}
    GraphEdge(const NodeType &i, const NodeType &o) : in_node(i), out_node(o) {}
    GraphEdge(const NodeType &i, const NodeType &o, const EdgeAttrType &a) : in_node(i), out_node(o), attr(a) {}
    GraphEdge(const GraphEdge &edge) = default;
    GraphEdge &operator=(const GraphEdge &edge) = default;
    void setAttribute(const EdgeAttrType &a) { attr = a; }
    bool operator>(const GraphEdge &e) const { return attr > e.attr; }
    bool operator<(const GraphEdge &e) const { return attr < e.attr; }
    NodeType out_node;
    NodeType in_node;
    EdgeAttrType attr;
};

template <typename NodeType, typename EdgeAttrType = int> class Graph {
public:
    Graph() {}
    GraphNode<NodeType> *node(const NodeType &id) { return graph_nodes[id]; }
    std::unordered_map<NodeType, GraphNode<NodeType> *> &nodes() { return graph_nodes; }
    void addNode(const NodeType &id) {
        if (graph_nodes.find(id) == graph_nodes.end()) {
            graph_nodes[id] = new GraphNode<NodeType>(id);
            adjacent_table[id] = std::unordered_map<NodeType, GraphEdge<NodeType, EdgeAttrType> *>();
        }
    }
    void printGraph() {
        for (auto out_it = adjacent_table.begin(); out_it != adjacent_table.end(); ++out_it) {
            NodeType out_id = out_it->first;
            for (auto in_it = adjacent_table[out_id].begin(); in_it != adjacent_table[out_id].end(); ++in_it) {
                NodeType in_id = in_it->first;
                std::cout << "out_node: " << out_id << ", in_node: " << in_id << std::endl;
            }
        }
    }
    void clear() {
        for (auto it = graph_nodes.begin(); it != graph_nodes.end(); ++it) {
            delete it->second;
        }
        graph_nodes.clear();
        for (auto out_it = adjacent_table.begin(); out_it != adjacent_table.end(); ++out_it) {
            NodeType out_id = out_it->first;
            for (auto in_it = adjacent_table[out_id].begin(); in_it != adjacent_table[out_id].end(); ++in_it) {
                delete in_it->second;
            }
            adjacent_table[out_id].clear();
        }
        adjacent_table.clear();
    }
    ~Graph() {
        std::cout << "graph clear" << std::endl;
        clear();
    }

protected:
    std::unordered_map<NodeType, GraphNode<NodeType> *> graph_nodes;
    std::unordered_map<NodeType, std::unordered_map<NodeType, GraphEdge<NodeType, EdgeAttrType> *>> adjacent_table;
};

template <typename NodeType, typename EdgeAttrType = int> class DirectedGraph : public Graph<NodeType, EdgeAttrType> {
public:
    DirectedGraph() : Graph<NodeType, EdgeAttrType>() {}
    void addEdge(const NodeType &a, const NodeType &b) { addEdge(a, b, EdgeAttrType()); }
    void addEdge(const NodeType &a, const NodeType &b, const EdgeAttrType &attr) {
        Graph<NodeType, EdgeAttrType>::addNode(a);
        Graph<NodeType, EdgeAttrType>::addNode(b);
        if (Graph<NodeType, EdgeAttrType>::adjacent_table[a].find(b) ==
            Graph<NodeType, EdgeAttrType>::adjacent_table[a].end()) {
            Graph<NodeType, EdgeAttrType>::adjacent_table[a][b] = new GraphEdge<NodeType, EdgeAttrType>(a, b, attr);
            ++Graph<NodeType, EdgeAttrType>::graph_nodes[a]->out_degree;
            ++Graph<NodeType, EdgeAttrType>::graph_nodes[b]->in_degree;
            succ_nodes[a].emplace_back(Graph<NodeType, EdgeAttrType>::graph_nodes[b]);
            pred_nodes[b].emplace_back(Graph<NodeType, EdgeAttrType>::graph_nodes[a]);
        }
    }
    std::unordered_map<NodeType, std::vector<GraphNode<NodeType> *>> &succ() { return succ_nodes; }
    std::unordered_map<NodeType, std::vector<GraphNode<NodeType> *>> &pred() { return pred_nodes; }
    std::vector<GraphNode<NodeType> *> &succ(const NodeType &id) { return succ_nodes[id]; }
    std::vector<GraphNode<NodeType> *> &pred(const NodeType &id) { return pred_nodes[id]; }
    void clear() {
        Graph<NodeType, EdgeAttrType>::clear();
        succ_nodes.clear();
        pred_nodes.clear();
    }
    ~DirectedGraph() {
        std::cout << "directed graph clear" << std::endl;
        clear();
    }

protected:
    std::unordered_map<NodeType, std::vector<GraphNode<NodeType> *>> succ_nodes;
    std::unordered_map<NodeType, std::vector<GraphNode<NodeType> *>> pred_nodes;
};

template <typename NodeType, typename EdgeAttrType = int> class UndirectedGraph : public Graph<NodeType, EdgeAttrType> {
public:
    UndirectedGraph() : Graph<NodeType, EdgeAttrType>() {}
    void addEdge(const NodeType &a, const NodeType &b) { addEdge(a, b, EdgeAttrType()); }
    void addEdge(const NodeType &a, const NodeType &b, const EdgeAttrType &attr) {
        Graph<NodeType, EdgeAttrType>::addNode(a);
        Graph<NodeType, EdgeAttrType>::addNode(b);
        if (Graph<NodeType, EdgeAttrType>::adjacent_table[a].find(b) ==
            Graph<NodeType, EdgeAttrType>::adjacent_table[a].end()) {
            Graph<NodeType, EdgeAttrType>::adjacent_table[a][b] = new GraphEdge<NodeType, EdgeAttrType>(a, b, attr);
            ++Graph<NodeType, EdgeAttrType>::graph_nodes[a]->out_degree;
            ++Graph<NodeType, EdgeAttrType>::graph_nodes[b]->in_degree;
        }
        if (Graph<NodeType, EdgeAttrType>::adjacent_table[b].find(a) ==
            Graph<NodeType, EdgeAttrType>::adjacent_table[b].end()) {
            Graph<NodeType, EdgeAttrType>::adjacent_table[b][a] = new GraphEdge<NodeType, EdgeAttrType>(b, a, attr);
            ++Graph<NodeType, EdgeAttrType>::graph_nodes[b]->out_degree;
            ++Graph<NodeType, EdgeAttrType>::graph_nodes[a]->in_degree;
        }
    }
};

} // namespace Utils

} // namespace Vernon

#endif // GRAPH_H

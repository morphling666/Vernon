#ifndef GRAPH_H
#define GRAPH_H

#include <eigen3/Eigen/Eigen>
#include <iostream>
#include <memory>
#include <unordered_map>
#include <vector>
#include <queue>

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
    NodeType identifier;
    int out_degree;
    int in_degree;
};

template <typename NodeType, typename EdgeAttrType> struct GraphEdge {
    GraphEdge() {}
    GraphEdge(const NodeType &o, const NodeType &i) : out_node(o), in_node(i) {}
    GraphEdge(const NodeType &o, const NodeType &i, const EdgeAttrType &a) : out_node(o), in_node(i), attr(a) {}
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
    GraphEdge<NodeType, EdgeAttrType> *edge(const NodeType &parent, const NodeType &child) {
        if (adjacent_table.find(parent) != adjacent_table.end()) {
            if (adjacent_table[parent].find(child) != adjacent_table[parent].end())
                return adjacent_table[parent][child];
        }
        return nullptr;
    }
    bool isEmpty() const { return !graph_nodes.size(); }
    size_t size() const { return graph_nodes.size(); }
    void deleteNode(const NodeType &id) {
        if (graph_nodes.find(id) != graph_nodes.end()) {
            for (auto it = adjacent_table[id].begin(); it != adjacent_table[id].end(); ++it) {
                --graph_nodes[it->first]->in_degree;
                delete it->second;
            }
            adjacent_table.erase(id);
            for (auto out_it = adjacent_table.begin(); out_it != adjacent_table.end(); ++out_it) {
                NodeType out_id = out_it->first;
                for (auto in_it = adjacent_table[out_id].begin(); in_it != adjacent_table[out_id].end(); ++in_it) {
                    if (in_it->first == id) {
                        --graph_nodes[out_id]->out_degree;
                        delete in_it->second;
                        break;
                    }
                }
                adjacent_table[out_id].erase(id);
            }
            delete graph_nodes[id];
            graph_nodes.erase(id);
        }
    }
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
    template <typename Func> void DFS(const NodeType &start_node, Func &&func) {
        std::unordered_map<NodeType, bool> visited;
        for (auto it = graph_nodes.begin(); it != graph_nodes.end(); ++it) {
            visited[it->first] = false;
        }
        DFSRecursive(start_node, visited, std::forward<Func>(func));
    }
    virtual ~Graph() {
        std::cout << "graph clear" << std::endl;
        clear();
    }

protected:
    template <typename Func>
    void DFSRecursive(const NodeType &node, std::unordered_map<NodeType, bool> &visited, Func &&func) {
        if (visited[node])
            return;
        func(graph_nodes[node]);
        visited[node] = true;
        for (auto it = adjacent_table[node].begin(); it != adjacent_table[node].end(); ++it) {
            DFSRecursive(it->first, visited, std::forward<Func>(func));
        }
    }
    std::unordered_map<NodeType, GraphNode<NodeType> *> graph_nodes;
    std::unordered_map<NodeType, std::unordered_map<NodeType, GraphEdge<NodeType, EdgeAttrType> *>> adjacent_table;
};

template <typename NodeType, typename EdgeAttrType = int> class DirectedGraph : public Graph<NodeType, EdgeAttrType> {
public:
    DirectedGraph() : Graph<NodeType, EdgeAttrType>() {}
    void substituteNode(const NodeType &from, const NodeType &to) {
        if (Graph<NodeType, EdgeAttrType>::graph_nodes.find(from) != Graph<NodeType, EdgeAttrType>::graph_nodes.end()) {
            for (auto it = Graph<NodeType, EdgeAttrType>::adjacent_table[from].begin();
                 it != Graph<NodeType, EdgeAttrType>::adjacent_table[from].end(); ++it) {
                addEdge(to, it->first, it->second->attr);
            }
            for (auto out_it = Graph<NodeType, EdgeAttrType>::adjacent_table.begin();
                 out_it != Graph<NodeType, EdgeAttrType>::adjacent_table.end(); ++out_it) {
                NodeType out_id = out_it->first;
                if (out_id != from) {
                    for (auto in_it = Graph<NodeType, EdgeAttrType>::adjacent_table[out_id].begin();
                         in_it != Graph<NodeType, EdgeAttrType>::adjacent_table[out_id].end(); ++in_it) {
                        if (in_it->first == from) {
                            addEdge(out_id, to, in_it->second->attr);
                            break;
                        }
                    }
                }
            }
            deleteNode(from);
        }
    }
    void deleteNode(const NodeType &id) {
        // Graph<NodeType, EdgeAttrType>::deleteNode(id);
        for (auto it = pred_nodes[id].begin(); it != pred_nodes[id].end();) {
            NodeType a = it->first;
            NodeType b = id;
            --Graph<NodeType, EdgeAttrType>::graph_nodes[a]->out_degree;
            --Graph<NodeType, EdgeAttrType>::graph_nodes[b]->in_degree;
            succ_nodes[a].erase(b);
            it = pred_nodes[b].erase(it);
            delete Graph<NodeType, EdgeAttrType>::adjacent_table[a][b];
            Graph<NodeType, EdgeAttrType>::adjacent_table[a].erase(b);
        }
        for (auto it = succ_nodes[id].begin(); it != succ_nodes[id].end();) {
            NodeType a = id;
            NodeType b = it->first;
            --Graph<NodeType, EdgeAttrType>::graph_nodes[a]->out_degree;
            --Graph<NodeType, EdgeAttrType>::graph_nodes[b]->in_degree;
            it = succ_nodes[a].erase(it);
            pred_nodes[b].erase(a);
            delete Graph<NodeType, EdgeAttrType>::adjacent_table[a][b];
            Graph<NodeType, EdgeAttrType>::adjacent_table[a].erase(b);
        }
        succ_nodes.erase(id);
        pred_nodes.erase(id);
        delete Graph<NodeType, EdgeAttrType>::graph_nodes[id];
        Graph<NodeType, EdgeAttrType>::graph_nodes.erase(id);
    }
    void addEdge(const NodeType &a, const NodeType &b) { addEdge(a, b, EdgeAttrType()); }
    void addEdge(const NodeType &a, const NodeType &b, const EdgeAttrType &attr) {
        Graph<NodeType, EdgeAttrType>::addNode(a);
        Graph<NodeType, EdgeAttrType>::addNode(b);
        if (Graph<NodeType, EdgeAttrType>::adjacent_table[a].find(b) ==
            Graph<NodeType, EdgeAttrType>::adjacent_table[a].end()) {
            Graph<NodeType, EdgeAttrType>::adjacent_table[a][b] = new GraphEdge<NodeType, EdgeAttrType>(a, b, attr);
            ++Graph<NodeType, EdgeAttrType>::graph_nodes[a]->out_degree;
            ++Graph<NodeType, EdgeAttrType>::graph_nodes[b]->in_degree;
            succ_nodes[a][b] = Graph<NodeType, EdgeAttrType>::graph_nodes[b];
            pred_nodes[b][a] = Graph<NodeType, EdgeAttrType>::graph_nodes[a];
        }
    }
    void deleteEdge(const NodeType &a, const NodeType &b) {
        if (Graph<NodeType, EdgeAttrType>::adjacent_table.find(a) !=
            Graph<NodeType, EdgeAttrType>::adjacent_table.end()) {
            if (Graph<NodeType, EdgeAttrType>::adjacent_table[a].find(b) !=
                Graph<NodeType, EdgeAttrType>::adjacent_table[a].end()) {
                --Graph<NodeType, EdgeAttrType>::graph_nodes[a]->out_degree;
                --Graph<NodeType, EdgeAttrType>::graph_nodes[b]->in_degree;
                succ_nodes[a].erase(b);
                pred_nodes[b].erase(a);
                delete Graph<NodeType, EdgeAttrType>::adjacent_table[a][b];
                Graph<NodeType, EdgeAttrType>::adjacent_table[a].erase(b);
            }
        }
    }
    std::unordered_map<NodeType, std::unordered_map<NodeType, GraphNode<NodeType> *>> &succ() { return succ_nodes; }
    std::unordered_map<NodeType, std::unordered_map<NodeType, GraphNode<NodeType> *>> &pred() { return pred_nodes; }
    std::unordered_map<NodeType, GraphNode<NodeType> *> &succ(const NodeType &id) { return succ_nodes[id]; }
    std::unordered_map<NodeType, GraphNode<NodeType> *> &pred(const NodeType &id) { return pred_nodes[id]; }
    std::vector<NodeType> topologicalSort() {
        std::vector<NodeType> topo;
        std::unordered_map<NodeType, int> in_degree;
        for (auto it = Graph<NodeType, EdgeAttrType>::graph_nodes.begin();
             it != Graph<NodeType, EdgeAttrType>::graph_nodes.end(); ++it) {
            in_degree[it->first] = it->second->in_degree;
            if (!it->second->in_degree) {
                topo.emplace_back(it->first);
            }
        }
        int start = 0;
        if (!topo.size()) {
            std::cout << "graph has loop" << std::endl;
            return std::vector<NodeType>();
        }
        recursiveTopoSort(topo, in_degree, start);
        return std::move(topo);
    }
    template<typename KeyType>
    std::vector<NodeType> determinateTopologicalSort(std::function<KeyType(const NodeType&)> key_func) {
        struct KeyValue {
            bool operator<(const KeyValue &kv) const {
                return key < kv.key;
            }
            KeyType key;
            NodeType value;
        };
        std::vector<NodeType> topo;
        std::unordered_map<NodeType, int> in_degree;
        std::priority_queue<KeyValue, std::vector<KeyValue>> heap;
        for (auto it = Graph<NodeType, EdgeAttrType>::graph_nodes.begin();
             it != Graph<NodeType, EdgeAttrType>::graph_nodes.end(); ++it) {
            in_degree[it->first] = it->second->in_degree;
            if (!it->second->in_degree) {
                heap.push(KeyValue{key_func(it->first), it->first});
            }
        }
        int start = 0;
        while (!heap.empty()) {
            topo.emplace_back(heap.top().value);
            heap.pop();
        }
        if (!topo.size()) {
            std::cout << "graph has loop" << std::endl;
            return std::vector<NodeType>();
        }
        recursiveDeterminateTopoSort<KeyType>(topo, in_degree, start, key_func);
        return std::move(topo);
    }
    void clear() {
        Graph<NodeType, EdgeAttrType>::clear();
        succ_nodes.clear();
        pred_nodes.clear();
    }
    ~DirectedGraph() {
        std::cout << "directed graph clear" << std::endl;
        clear();
    }

private:
    void recursiveTopoSort(std::vector<NodeType> &topo, std::unordered_map<NodeType, int> &in_degree, int start) {
        if (topo.size() == Graph<NodeType, EdgeAttrType>::size())
            return;
        int pre_start = topo.size();
        for (int i = start; i < topo.size(); ++i) {
            std::unordered_map<NodeType, GraphNode<NodeType> *> &s_nodes = succ(topo[i]);
            for (auto it = s_nodes.begin(); it != s_nodes.end(); ++it) {
                --in_degree[it->first];
                if (!in_degree[it->first]) {
                    topo.emplace_back(it->first);
                }
            }
        }
        if (topo.size() == pre_start && topo.size() < Graph<NodeType, EdgeAttrType>::size()) {
            std::cout << "graph has loop" << std::endl;
            return;
        }
        recursiveTopoSort(topo, in_degree, pre_start);
    }
    template<typename KeyType>
    void recursiveDeterminateTopoSort(std::vector<NodeType> &topo, std::unordered_map<NodeType, int> &in_degree,
            int start, std::function<KeyType(const NodeType&)> key_func) {
        struct KeyValue {
            bool operator<(const KeyValue &kv) const {
                return key < kv.key;
            }
            KeyType key;
            NodeType value;
        };
        if (topo.size() == Graph<NodeType, EdgeAttrType>::size())
            return;
        int pre_start = topo.size();
        std::priority_queue<KeyValue, std::vector<KeyValue>> heap;
        for (int i = start; i < topo.size(); ++i) {
            std::unordered_map<NodeType, GraphNode<NodeType> *> &s_nodes = succ(topo[i]);
            for (auto it = s_nodes.begin(); it != s_nodes.end(); ++it) {
                --in_degree[it->first];
                if (!in_degree[it->first]) {
                    heap.push(KeyValue{key_func(it->first), it->first});
                }
            }
        }
        while (!heap.empty()) {
            topo.emplace_back(heap.top().value);
            heap.pop();
        }
        if (topo.size() == pre_start && topo.size() < Graph<NodeType, EdgeAttrType>::size()) {
            std::cout << "graph has loop" << std::endl;
            return;
        }
        recursiveDeterminateTopoSort<KeyType>(topo, in_degree, pre_start, key_func);
    }
protected:
    std::unordered_map<NodeType, std::unordered_map<NodeType, GraphNode<NodeType> *>> succ_nodes;
    std::unordered_map<NodeType, std::unordered_map<NodeType, GraphNode<NodeType> *>> pred_nodes;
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

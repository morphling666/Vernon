#ifndef GRAPH_H
#define GRAPH_H

#include <eigen3/Eigen/Eigen>
#include <iostream>
#include <memory>
#include <queue>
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
    NodeType identifier;
    int out_degree;
    int in_degree;
};

template <typename NodeType, typename EdgeAttrType> struct GraphEdge {
    GraphEdge() {}
    GraphEdge(GraphNode<NodeType> *o, GraphNode<NodeType> *i) : out_node(o), in_node(i) {}
    GraphEdge(GraphNode<NodeType> *o, GraphNode<NodeType> *i, const EdgeAttrType &a)
        : out_node(o), in_node(i), attr(a) {}

    bool operator>(const GraphEdge &e) const { return attr > e.attr; }
    bool operator==(const GraphEdge &e) const { return attr == e.attr; }
    bool operator<(const GraphEdge &e) const { return attr < e.attr; }
    GraphNode<NodeType> *out_node;
    GraphNode<NodeType> *in_node;
    EdgeAttrType attr;
};

template <typename NodeType, typename EdgeAttrType = int> class Graph {
    static_assert(std::is_copy_constructible_v<EdgeAttrType>, "EdgeAttrType must be copy constructible");
    static_assert(std::is_move_constructible_v<EdgeAttrType>, "EdgeAttrType must be move constructible");
    static_assert(std::is_copy_assignable_v<EdgeAttrType>, "EdgeAttrType must be copy assignable");
    static_assert(std::is_move_assignable_v<EdgeAttrType>, "EdgeAttrType must be copy assignable");

public:
    Graph() = default;
    Graph(const Graph &graph) noexcept { *this = graph; }
    Graph(Graph &&graph) noexcept { *this = std::move(graph); }
    Graph &operator=(const Graph &graph) noexcept {
        clear();
        for (auto out_it = graph.adjacent_table.begin(); out_it != graph.adjacent_table.end(); ++out_it) {
            auto &edges = out_it->second;
            addNode(out_it->first);
            for (auto in_it = edges.begin(); in_it != edges.end(); ++in_it) {
                addNode(in_it->first);
                GraphNode<NodeType> *o = graph_nodes[out_it->first].get();
                GraphNode<NodeType> *i = graph_nodes[in_it->first].get();
                adjacent_table[out_it->first][in_it->first] =
                    std::make_unique<GraphEdge<NodeType, EdgeAttrType>>(o, i, in_it->second->attr);
            }
        }
        return *this;
    }
    Graph &operator=(Graph &&graph) noexcept {
        graph_nodes = std::move(graph.graph_nodes);
        adjacent_table = std::move(graph.adjacent_table);
        return *this;
    }
    const GraphNode<NodeType> *node(const NodeType &id) const {
        auto it = graph_nodes.find(id);
        if (it != graph_nodes.end())
            return it->second.get();
        return nullptr;
    }
    const std::unordered_map<NodeType, std::unique_ptr<GraphNode<NodeType>>> &nodes() const { return graph_nodes; }
    const GraphEdge<NodeType, EdgeAttrType> *edge(const NodeType &parent, const NodeType &child) const {
        auto parent_it = adjacent_table.find(parent);
        if (parent_it != adjacent_table.end()) {
            auto child_it = parent_it->second.find(child);
            if (child_it != parent_it->second.end())
                return child_it->second.get();
        }
        return nullptr;
    }
    bool empty() const { return !graph_nodes.size(); }
    size_t size() const { return graph_nodes.size(); }
    void deleteNode(const NodeType &id) {
        if (graph_nodes.find(id) != graph_nodes.end()) {
            for (auto it = adjacent_table[id].begin(); it != adjacent_table[id].end(); ++it) {
                --graph_nodes[it->first]->in_degree;
            }
            adjacent_table.erase(id);
            for (auto out_it = adjacent_table.begin(); out_it != adjacent_table.end(); ++out_it) {
                NodeType out_id = out_it->first;
                for (auto in_it = adjacent_table[out_id].begin(); in_it != adjacent_table[out_id].end(); ++in_it) {
                    if (in_it->first == id) {
                        --graph_nodes[out_id]->out_degree;
                        break;
                    }
                }
                adjacent_table[out_id].erase(id);
            }
            graph_nodes.erase(id);
        }
    }
    void addNode(const NodeType &id) {
        if (graph_nodes.find(id) == graph_nodes.end()) {
            graph_nodes[id] = std::make_unique<GraphNode<NodeType>>(id);
            adjacent_table[id] = std::unordered_map<NodeType, std::unique_ptr<GraphEdge<NodeType, EdgeAttrType>>>();
        }
    }
    friend std::ostream &operator<<(std::ostream &o, const Graph &graph) {
        for (auto out_it = graph.adjacent_table.begin(); out_it != graph.adjacent_table.end(); ++out_it) {
            NodeType out_id = out_it->first;
            for (auto in_it = graph.adjacent_table.at(out_id).begin(); in_it != graph.adjacent_table.at(out_id).end();
                 ++in_it) {
                NodeType in_id = in_it->first;
                o << "out_node: " << out_id << ", in_node: " << in_id << std::endl;
            }
        }
        return o;
    }
    void clear() {
        graph_nodes.clear();
        adjacent_table.clear();
    }
    template <typename Func> void DFS(const NodeType &start_node, Func &&func) {
        std::unordered_map<NodeType, bool> visited;
        for (auto it = graph_nodes.begin(); it != graph_nodes.end(); ++it) {
            visited[it->first] = false;
        }
        DFSRecursive(start_node, visited, std::forward<Func>(func));
    }
    virtual ~Graph() = default;

protected:
    template <typename Func>
    void DFSRecursive(const NodeType &node, std::unordered_map<NodeType, bool> &visited, Func &&func) {
        if (visited[node])
            return;
        std::forward<Func>(func)(graph_nodes[node].get());
        visited[node] = true;
        for (auto it = adjacent_table[node].begin(); it != adjacent_table[node].end(); ++it) {
            DFSRecursive(it->first, visited, std::forward<Func>(func));
        }
    }
    std::unordered_map<NodeType, std::unique_ptr<GraphNode<NodeType>>> graph_nodes;
    std::unordered_map<NodeType, std::unordered_map<NodeType, std::unique_ptr<GraphEdge<NodeType, EdgeAttrType>>>>
        adjacent_table;
};

template <typename NodeType, typename EdgeAttrType = int> class DirectedGraph : public Graph<NodeType, EdgeAttrType> {
    using GraphBaseType = Graph<NodeType, EdgeAttrType>;

public:
    DirectedGraph() = default;
    DirectedGraph(const DirectedGraph &graph) { *this = graph; }
    DirectedGraph(DirectedGraph &&graph) { *this = std::move(graph); }
    DirectedGraph &operator=(const DirectedGraph &graph) {
        clear();
        for (auto out_it = graph.adjacent_table.begin(); out_it != graph.adjacent_table.end(); ++out_it) {
            auto &edges = out_it->second;
            for (auto in_it = edges.begin(); in_it != edges.end(); ++in_it) {
                addEdge(out_it->first, in_it->first, in_it->second->attr);
                succ_nodes[out_it->first][in_it->first] = GraphBaseType::graph_nodes[in_it->first].get();
                pred_nodes[in_it->first][out_it->first] = GraphBaseType::graph_nodes[out_it->first].get();
            }
        }
        return *this;
    }
    DirectedGraph &operator=(DirectedGraph &&graph) {
        GraphBaseType::operator=(std::move(graph));
        succ_nodes = std::move(graph.succ_nodes);
        pred_nodes = std::move(graph.succ_nodes);
        return *this;
    }
    void substituteNode(const NodeType &from, const NodeType &to) {
        if (GraphBaseType::graph_nodes.find(from) != GraphBaseType::graph_nodes.end()) {
            for (auto it = GraphBaseType::adjacent_table[from].begin(); it != GraphBaseType::adjacent_table[from].end();
                 ++it) {
                addEdge(to, it->first, it->second->attr);
            }
            for (auto out_it = GraphBaseType::adjacent_table.begin(); out_it != GraphBaseType::adjacent_table.end();
                 ++out_it) {
                NodeType out_id = out_it->first;
                if (out_id != from) {
                    for (auto in_it = GraphBaseType::adjacent_table[out_id].begin();
                         in_it != GraphBaseType::adjacent_table[out_id].end(); ++in_it) {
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
        for (auto it = pred_nodes[id].begin(); it != pred_nodes[id].end();) {
            NodeType a = it->first;
            NodeType b = id;
            --GraphBaseType::graph_nodes[a]->out_degree;
            --GraphBaseType::graph_nodes[b]->in_degree;
            succ_nodes[a].erase(b);
            it = pred_nodes[b].erase(it);
            GraphBaseType::adjacent_table[a].erase(b);
        }
        for (auto it = succ_nodes[id].begin(); it != succ_nodes[id].end();) {
            NodeType a = id;
            NodeType b = it->first;
            --GraphBaseType::graph_nodes[a]->out_degree;
            --GraphBaseType::graph_nodes[b]->in_degree;
            it = succ_nodes[a].erase(it);
            pred_nodes[b].erase(a);
            GraphBaseType::adjacent_table[a].erase(b);
        }
        succ_nodes.erase(id);
        pred_nodes.erase(id);
        GraphBaseType::graph_nodes.erase(id);
    }
    void addNode(const NodeType &id) {
        GraphBaseType::addNode(id);
        if (!pred_nodes.count(id))
            pred_nodes[id] = std::unordered_map<NodeType, GraphNode<NodeType> *>();
        if (!succ_nodes.count(id))
            succ_nodes[id] = std::unordered_map<NodeType, GraphNode<NodeType> *>();
    }
    void addEdge(const NodeType &a, const NodeType &b) { addEdge(a, b, EdgeAttrType()); }
    void addEdge(const NodeType &a, const NodeType &b, const EdgeAttrType &attr) {
        addNode(a);
        addNode(b);
        if (GraphBaseType::adjacent_table[a].find(b) == GraphBaseType::adjacent_table[a].end()) {
            GraphBaseType::adjacent_table[a][b] = std::make_unique<GraphEdge<NodeType, EdgeAttrType>>(
                GraphBaseType::graph_nodes[a].get(), GraphBaseType::graph_nodes[b].get(), attr);
            ++GraphBaseType::graph_nodes[a]->out_degree;
            ++GraphBaseType::graph_nodes[b]->in_degree;
            succ_nodes[a][b] = GraphBaseType::graph_nodes[b].get();
            pred_nodes[b][a] = GraphBaseType::graph_nodes[a].get();
        }
    }
    void deleteEdge(const NodeType &a, const NodeType &b) {
        if (GraphBaseType::adjacent_table.find(a) != GraphBaseType::adjacent_table.end()) {
            if (GraphBaseType::adjacent_table[a].find(b) != GraphBaseType::adjacent_table[a].end()) {
                --GraphBaseType::graph_nodes[a]->out_degree;
                --GraphBaseType::graph_nodes[b]->in_degree;
                succ_nodes[a].erase(b);
                pred_nodes[b].erase(a);
                GraphBaseType::adjacent_table[a].erase(b);
            }
        }
    }
    const std::unordered_map<NodeType, std::unordered_map<NodeType, GraphNode<NodeType> *>> &succ() const {
        return succ_nodes;
    }
    const std::unordered_map<NodeType, std::unordered_map<NodeType, GraphNode<NodeType> *>> &pred() const {
        return pred_nodes;
    }
    const std::unordered_map<NodeType, GraphNode<NodeType> *> &succ(const NodeType &id) const {
        return succ_nodes.at(id);
    }
    const std::unordered_map<NodeType, GraphNode<NodeType> *> &pred(const NodeType &id) const {
        return pred_nodes.at(id);
    }
    std::vector<NodeType> topologicalSort() {
        std::vector<NodeType> topo;
        std::unordered_map<NodeType, int> in_degree;
        for (auto it = GraphBaseType::graph_nodes.begin(); it != GraphBaseType::graph_nodes.end(); ++it) {
            in_degree[it->first] = it->second->in_degree;
            if (!it->second->in_degree) {
                topo.emplace_back(it->first);
            }
        }
        int start = 0;
        if (!topo.size()) {
            return std::vector<NodeType>();
        }
        recursiveTopoSort(topo, in_degree, start);
        return topo;
    }
    template <typename KeyType>
    std::vector<NodeType> determinateTopologicalSort(std::function<KeyType(const NodeType &)> key_func) {
        struct KeyValue {
            bool operator<(const KeyValue &kv) const { return key < kv.key; }
            KeyType key;
            NodeType value;
        };
        std::vector<NodeType> topo;
        std::unordered_map<NodeType, int> in_degree;
        std::priority_queue<KeyValue, std::vector<KeyValue>> heap;
        for (auto it = GraphBaseType::graph_nodes.begin(); it != GraphBaseType::graph_nodes.end(); ++it) {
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
            return std::vector<NodeType>();
        }
        recursiveDeterminateTopoSort<KeyType>(topo, in_degree, start, key_func);
        return topo;
    }
    void clear() {
        Graph<NodeType, EdgeAttrType>::clear();
        succ_nodes.clear();
        pred_nodes.clear();
    }

private:
    void recursiveTopoSort(std::vector<NodeType> &topo, std::unordered_map<NodeType, int> &in_degree, int start) {
        if (topo.size() == GraphBaseType::size())
            return;
        int pre_start = topo.size();
        for (int i = start; i < topo.size(); ++i) {
            const std::unordered_map<NodeType, GraphNode<NodeType> *> &s_nodes = succ(topo[i]);
            for (auto it = s_nodes.begin(); it != s_nodes.end(); ++it) {
                --in_degree[it->first];
                if (!in_degree[it->first]) {
                    topo.emplace_back(it->first);
                }
            }
        }
        if (topo.size() == pre_start && topo.size() < GraphBaseType::size()) {
            return;
        }
        recursiveTopoSort(topo, in_degree, pre_start);
    }
    template <typename KeyType>
    void recursiveDeterminateTopoSort(std::vector<NodeType> &topo, std::unordered_map<NodeType, int> &in_degree,
                                      int start, const std::function<KeyType(const NodeType &)> &key_func) {
        struct KeyValue {
            bool operator<(const KeyValue &kv) const { return key < kv.key; }
            KeyType key;
            NodeType value;
        };
        if (topo.size() == GraphBaseType::size())
            return;
        int pre_start = topo.size();
        std::priority_queue<KeyValue, std::vector<KeyValue>> heap;
        for (int i = start; i < topo.size(); ++i) {
            const std::unordered_map<NodeType, GraphNode<NodeType> *> &s_nodes = succ(topo[i]);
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
        if (topo.size() == pre_start && topo.size() < GraphBaseType::size()) {
            return;
        }
        recursiveDeterminateTopoSort<KeyType>(topo, in_degree, pre_start, key_func);
    }

protected:
    std::unordered_map<NodeType, std::unordered_map<NodeType, GraphNode<NodeType> *>> succ_nodes;
    std::unordered_map<NodeType, std::unordered_map<NodeType, GraphNode<NodeType> *>> pred_nodes;
};

template <typename NodeType, typename EdgeAttrType = int> class UndirectedGraph : public Graph<NodeType, EdgeAttrType> {
    using GraphBaseType = Graph<NodeType, EdgeAttrType>;

public:
    UndirectedGraph() = default;
    UndirectedGraph(const UndirectedGraph &graph) { *this = graph; }
    UndirectedGraph(UndirectedGraph &&graph) { *this = std::move(graph); }
    UndirectedGraph &operator=(const UndirectedGraph &graph) {
        GraphBaseType::clear();
        for (auto out_it = graph.adjacent_table.begin(); out_it != graph.adjacent_table.end(); ++out_it) {
            auto &edges = out_it->second;
            for (auto in_it = edges.begin(); in_it != edges.end(); ++in_it) {
                addEdge(out_it->first, in_it->first, in_it->second->attr);
            }
        }
        return *this;
    }
    UndirectedGraph &operator=(UndirectedGraph &&graph) {
        GraphBaseType::operator=(std::move(graph));
        return *this;
    }
    void addEdge(const NodeType &a, const NodeType &b) { addEdge(a, b, EdgeAttrType()); }
    void addEdge(const NodeType &a, const NodeType &b, const EdgeAttrType &attr) {
        GraphBaseType::addNode(a);
        GraphBaseType::addNode(b);
        if (GraphBaseType::adjacent_table[a].find(b) == GraphBaseType::adjacent_table[a].end()) {
            GraphBaseType::adjacent_table[a][b] = std::make_unique<GraphEdge<NodeType, EdgeAttrType>>(
                GraphBaseType::graph_nodes[a].get(), GraphBaseType::graph_nodes[b].get(), attr);
            ++GraphBaseType::graph_nodes[a]->out_degree;
            ++GraphBaseType::graph_nodes[b]->in_degree;
        }
        if (GraphBaseType::adjacent_table[b].find(a) == GraphBaseType::adjacent_table[b].end()) {
            GraphBaseType::adjacent_table[b][a] = std::make_unique<GraphEdge<NodeType, EdgeAttrType>>(
                GraphBaseType::graph_nodes[b].get(), GraphBaseType::graph_nodes[a].get(), attr);
            ++GraphBaseType::graph_nodes[b]->out_degree;
            ++GraphBaseType::graph_nodes[a]->in_degree;
        }
    }
};

} // namespace Utils

} // namespace Vernon

#endif // GRAPH_H

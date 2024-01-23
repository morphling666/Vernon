#include "utils/graph.h"

int main() {
    Vernon::Utils::DirectedGraph<std::string, float> di_graph;
    std::cout << "directed graph test start" << std::endl;
    di_graph.addEdge("a", "b");
    di_graph.addEdge("b", "c", 6.f);
    di_graph.addEdge("c", "d", 1.f);
    // di_graph.addEdge("d", "b", 2.f);
    di_graph.addEdge("b", "e", 2.f);
    di_graph.addEdge("e", "d", 2.f);
    di_graph.deleteNode("b");
    di_graph.printGraph();
    std::unordered_map<std::string, Vernon::Utils::GraphNode<std::string> *> &succ_nodes = di_graph.succ("a");
    for (auto &node : succ_nodes) {
        std::cout << "succ of a : " << node.first << std::endl;
    }
    std::unordered_map<std::string, Vernon::Utils::GraphNode<std::string> *> &pred_nodes = di_graph.pred("b");
    for (auto &node : pred_nodes) {
        std::cout << "pred of b : " << node.first << std::endl;
    }
    std::unordered_map<std::string, Vernon::Utils::GraphNode<std::string> *> &nodes = di_graph.nodes();
    for (auto &node : nodes) {
        std::cout << "node: " << node.first << ",in_degree=" << node.second->in_degree
                  << ",out_degree=" << node.second->out_degree << std::endl;
    }
    std::vector<std::string> topo = di_graph.topologicalSort();
    for (auto &node : topo) {
        std::cout << "topo node: " << node << std::endl;
    }
    std::unordered_map<std::string, int> key_map = {{"a", 10}, {"b", 3}, {"c", 4}, {"d", 3}, {"e", 5}};
    std::vector<std::string> deter_topo =
        di_graph.determinateTopologicalSort<int>([&key_map](const std::string &node) { return key_map[node]; });
    for (auto &node : deter_topo) {
        std::cout << "deter topo node: " << node << std::endl;
    }
    std::cout << "undirected graph test start" << std::endl;
    Vernon::Utils::UndirectedGraph<std::string> und_graph;
    und_graph.addEdge("a", "b");
    und_graph.addEdge("b", "c");
    und_graph.addEdge("c", "a");
    und_graph.printGraph();
    return 0;
}

#include "utils/graph.h"
#include <gtest/gtest.h>
using namespace vernon;

TEST(GraphTest, DiGraphBasic) {
    utils::DirectedGraph<std::string, float> di_graph;
    di_graph.addEdge("a", "b");
    di_graph.addEdge("b", "c", 6.f);
    di_graph.addEdge("c", "d", 1.f);
    di_graph.addEdge("b", "e", 2.f);
    di_graph.addEdge("e", "d", 2.f);

    const std::unordered_map<std::string, utils::GraphNode<std::string> *> &succ_nodes = di_graph.succ("a");
    EXPECT_EQ(succ_nodes.size(), 1);
    EXPECT_EQ(succ_nodes.count("b"), 1);

    const std::unordered_map<std::string, utils::GraphNode<std::string> *> &pred_nodes = di_graph.pred("b");
    EXPECT_EQ(pred_nodes.size(), 1);
    EXPECT_EQ(pred_nodes.count("a"), 1);

    const std::unordered_map<std::string, std::unique_ptr<utils::GraphNode<std::string>>> &nodes = di_graph.nodes();
    EXPECT_EQ(nodes.size(), 5);
    EXPECT_EQ(di_graph.node("a")->in_degree, 0);
    EXPECT_EQ(di_graph.node("a")->out_degree, 1);

    EXPECT_EQ(di_graph.node("b")->in_degree, 1);
    EXPECT_EQ(di_graph.node("b")->out_degree, 2);

    EXPECT_EQ(di_graph.node("c")->in_degree, 1);
    EXPECT_EQ(di_graph.node("c")->out_degree, 1);

    EXPECT_EQ(di_graph.node("d")->in_degree, 2);
    EXPECT_EQ(di_graph.node("d")->out_degree, 0);

    EXPECT_EQ(di_graph.node("e")->in_degree, 1);
    EXPECT_EQ(di_graph.node("e")->out_degree, 1);

    // bigger one will first
    std::vector<std::string> topo =
        di_graph.determinateTopologicalSort<std::string>([](const std::string &node) -> std::string { return node; });
    std::vector<std::string> topo_golden_ref{"a", "b", "e", "c", "d"};
    for (size_t i = 0; i < topo.size(); ++i) {
        EXPECT_EQ(topo[i], topo_golden_ref[i]);
    }
    // test copy
    utils::DirectedGraph<std::string, float> di_graph_copy(di_graph);
    topo = di_graph_copy.determinateTopologicalSort<std::string>(
        [](const std::string &node) -> std::string { return node; });
    for (size_t i = 0; i < topo.size(); ++i) {
        EXPECT_EQ(topo[i], topo_golden_ref[i]);
    }
    // test move
    utils::DirectedGraph<std::string, float> di_graph_move = std::move(di_graph);
    topo = di_graph_move.determinateTopologicalSort<std::string>(
        [](const std::string &node) -> std::string { return node; });
    for (size_t i = 0; i < topo.size(); ++i) {
        EXPECT_EQ(topo[i], topo_golden_ref[i]);
    }
}

TEST(GraphTest, DiGraphOperation) {
    utils::DirectedGraph<std::string, float> di_graph;
    di_graph.addEdge("a", "b");
    di_graph.addEdge("b", "c", 6.f);
    di_graph.addEdge("c", "d", 1.f);
    di_graph.addEdge("b", "e", 2.f);
    di_graph.addEdge("e", "d", 2.f);
    di_graph.deleteNode("b");
    const std::unordered_map<std::string, utils::GraphNode<std::string> *> &succ_nodes = di_graph.succ("a");
    EXPECT_EQ(succ_nodes.size(), 0);

    // std::unordered_map<std::string, vernon::utils::GraphNode<std::string> *> &pred_nodes = di_graph.pred("b");
    // EXPECT_EQ(pred_nodes.size(), 1);
    // EXPECT_EQ(pred_nodes.count("a"), 1);

    const std::unordered_map<std::string, std::unique_ptr<utils::GraphNode<std::string>>> &nodes = di_graph.nodes();
    EXPECT_EQ(nodes.size(), 4);
    EXPECT_EQ(di_graph.node("a")->in_degree, 0);
    EXPECT_EQ(di_graph.node("a")->out_degree, 0);

    EXPECT_EQ(di_graph.node("c")->in_degree, 0);
    EXPECT_EQ(di_graph.node("c")->out_degree, 1);

    EXPECT_EQ(di_graph.node("d")->in_degree, 2);
    EXPECT_EQ(di_graph.node("d")->out_degree, 0);

    EXPECT_EQ(di_graph.node("e")->in_degree, 0);
    EXPECT_EQ(di_graph.node("e")->out_degree, 1);
}

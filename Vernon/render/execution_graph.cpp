#include "execution_graph.h"

namespace vernon::render {

ExecutionGraph::ExecutionGraph() {}

void ExecutionGraph::finalize() { sequence_ = graph_.topologicalSort(); }

void ExecutionGraph::addDependency(const ExecutableNode *depender, const ExecutableNode *dependee) {
    graph_.addEdge(const_cast<ExecutableNode *>(depender), const_cast<ExecutableNode *>(dependee));
    finalize();
}

void ExecutionGraph::removeNode(const ExecutableNode *node) {
    ExecutableNode *mutable_node = const_cast<ExecutableNode *>(node);
    if (node_offset_.count(mutable_node)) {
        size_t offset = node_offset_[mutable_node];
        if (offset != nodes_.size() - 1) {
            ExecutableNode *last = nodes_.back().get();
            std::swap(nodes_[offset], nodes_.back());
            node_offset_[last] = offset;
        }
        nodes_.pop_back();
        node_offset_.erase(mutable_node);
        finalize();
    }
}

void ExecutionGraph::clear() {
    sequence_.clear();
    nodes_.clear();
    node_offset_.clear();
    graph_.clear();
}

void ExecutionGraph::execute() {
    for (auto *node : sequence_) {
        node->before();
        node->execute();
        node->after();
    }
}

ExecutionGraph::~ExecutionGraph() { clear(); }

} // namespace vernon::render

#pragma once
#ifndef VERNON_EXECUTION_GRAPH_H
#define VERNON_EXECUTION_GRAPH_H

#include "executable_node.h"
#include "utils/graph.h"

#include <memory>
#include <unordered_map>
#include <vector>

namespace vernon::render {

/// Topo schedule of heterogeneous ExecutableNodes (graphics / compute / vjp / module).
/// Schedules work; does not compose Program assets (see program::ProgramGraph).
class ExecutionGraph {
public:
    ExecutionGraph();

    template <typename T, typename... Args> T *buildNode(Args &&...args) {
        auto &node = nodes_.emplace_back(std::make_unique<T>(std::forward<Args>(args)...));
        node_offset_[node.get()] = nodes_.size() - 1;
        graph_.addNode(node.get());
        finalize();
        return dynamic_cast<T *>(node.get());
    }

    void removeNode(const ExecutableNode *node);
    void addDependency(const ExecutableNode *depender, const ExecutableNode *dependee);
    void clear();
    void finalize();
    void execute();

    ~ExecutionGraph();

protected:
    std::vector<std::unique_ptr<ExecutableNode>> nodes_;
    std::unordered_map<ExecutableNode *, size_t> node_offset_;
    utils::DirectedGraph<ExecutableNode *> graph_;
    std::vector<ExecutableNode *> sequence_;
};

} // namespace vernon::render

#endif

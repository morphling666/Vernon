#pragma once
#ifndef RENDER_GRAPH_H
#define RENDER_GRAPH_H

#include "execution_graph.h"
#include "render_pass.h"

namespace vernon {
namespace render {

/// Thin compat wrapper around ExecutionGraph. Prefer buildNode / execute().
class RenderGraph : public ExecutionGraph {
public:
    template <typename T, typename... Args> T *buildPass(Args &&...args) {
        return buildNode<T>(std::forward<Args>(args)...);
    }

    void removePass(const RenderPass *pass) { removeNode(pass); }

    void addDependency(const RenderPass *depender, const RenderPass *dependee) {
        ExecutionGraph::addDependency(depender, dependee);
    }

    void render() { execute(); }
};

} // namespace render
} // namespace vernon

#endif

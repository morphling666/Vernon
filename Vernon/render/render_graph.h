#pragma once
#ifndef RENDER_GRAPH_H
#define RENDER_GRAPH_H

#include "mesh_render_pass.h"
#include "render_pass.h"
#include "utils/graph.h"

namespace Vernon {
namespace Render {

class RenderGraph {
public:
    RenderGraph();

    template <typename T, typename... Args> T *buildPass(Args &&...args) {
        auto &pass = render_passes.emplace_back(std::make_unique<T>(std::forward<Args>(args)...));
        pass_offset[pass.get()] = render_passes.size() - 1;
        render_graph.addNode(pass.get());
        finalize();
        return dynamic_cast<T *>(pass.get());
    }
    void removePass(const RenderPass *pass);

    void addDependency(const RenderPass *depender, const RenderPass *dependee);
    void clear();
    void finalize();
    void render(Scene *scene);
    void update();
    ~RenderGraph();

protected:
    std::vector<std::unique_ptr<RenderPass>> render_passes;
    std::unordered_map<RenderPass *, size_t> pass_offset;
    Utils::DirectedGraph<RenderPass *> render_graph;
    std::vector<RenderPass *> render_sequence;
};

} // namespace Render
} // namespace Vernon

#endif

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
    void setFixedThreadNumber(int thread_num);
    inline RenderPassHandle allocateHandle() { return Utils::firstMissingNonNegative(used_handles); }
    template <typename T, typename... Args> std::shared_ptr<T> buildPass(Args &&...args) {
        RenderPassHandle handle = allocateHandle();
        std::shared_ptr<T> pass = std::make_shared<T>(std::forward<Args>(args)...);
        pass->handle() = handle;
        render_pass_map[handle] = pass;
        render_graph.addNode(handle);
        used_handles.insert(handle);
        finalize();
        return pass;
    }
    template <typename T> std::shared_ptr<T> getPass(RenderPassHandle handle) {
        if (!render_pass_map.count(handle)) {
            printf("not find render pass\n");
            return nullptr;
        }
        return std::dynamic_pointer_cast<T>(render_pass_map[handle]);
    }
    void addDependency(const std::shared_ptr<RenderPass> &depender, const std::shared_ptr<RenderPass> &dependee);
    void clear();
    void finalize();
    void render(Scene *scene);
    void update();
    ~RenderGraph();

protected:
    int thread_num;
    std::vector<RenderPassHandle> render_sequence;
    std::unordered_map<std::string_view, RenderPassHandle> name_to_handle;
    std::unordered_set<RenderPassHandle> used_handles;
    std::unordered_map<RenderPassHandle, std::shared_ptr<RenderPass>> render_pass_map;
    Utils::DirectedGraph<RenderPassHandle> render_graph;
};

} // namespace Render
} // namespace Vernon

#endif

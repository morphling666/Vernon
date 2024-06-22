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
    template <typename T, typename... Args> RenderPassHandle buildPass(Args &&...args) {
        RenderPassHandle handle = allocateHandle();
        render_pass_map[handle] = std::make_shared<T>(std::forward<Args>(args)...);
        render_graph.addNode(handle);
        used_handles.insert(handle);
        return handle;
    }
    template <typename T> std::shared_ptr<T> getPass(const std::string_view &name) {
        if (!name_to_handle.count(name)) {
            printf("not find render pass\n");
            return nullptr;
        }
        return std::dynamic_pointer_cast<T>(render_pass_map[name_to_handle[name]]);
    }
    template <typename T> std::shared_ptr<T> getPass(RenderPassHandle handle) {
        if (!render_pass_map.count(handle)) {
            printf("not find render pass\n");
            return nullptr;
        }
        return std::dynamic_pointer_cast<T>(render_pass_map[handle]);
    }
    void addDependency(RenderPassHandle depender, RenderPassHandle dependee);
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

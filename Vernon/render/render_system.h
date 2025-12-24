#ifndef VERNON_RENDER_SYSTEM_H
#define VERNON_RENDER_SYSTEM_H

#include "arch/ecs/system.h"
#include "pass/render_group.h"
#include "render_graph.h"

namespace vernon {

class Scene;

namespace render {

class RenderSystem : SystemBase {
public:
    RenderSystem(Scene *scene);
    void update() override;
    /// \brief build render pass into render graph
    template <typename RenderPassType, typename... Args> RenderPassType *buildRenderPass(Args &&...args) {
        return render_graph_.buildPass<RenderPassType>(std::forward<Args>(args)...);
    }
    /// \brief build dependency of render pass to determine sequence
    void addDependency(render::RenderPass *depender, render::RenderPass *dependee) {
        render_graph_.addDependency(depender, dependee);
    }

private:
    /// \brief culling on bound-level
    void broadCulling(const geometry::Frustum3f &region);

    Scene *scene_;

    SurfaceMeshPass *mesh_pass_;

    RenderGraph render_graph_;

    std::vector<Primitive3f *> visible_comps_;
};

} // namespace render
} // namespace vernon

#endif
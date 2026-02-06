#ifndef VERNON_RENDER_SYSTEM_H
#define VERNON_RENDER_SYSTEM_H

#include "arch/ecs/system.h"
#include "render_graph.h"
#include "scene/scene.h"
#include "utils/types.h"

namespace vernon::render {

class RenderSystem : public SystemBase {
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
    /// \brief collect instance and bind stream
    void prolog();

    Scene *scene_;

    SurfaceMeshInstanceRenderer *renderer_;

    RenderGraph render_graph_;

    u32 last_visible_version_{0};
};

} // namespace vernon::render

#endif
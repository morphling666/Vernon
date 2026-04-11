#ifndef VERNON_RENDER_SYSTEM_H
#define VERNON_RENDER_SYSTEM_H

#include "arch/ecs/system.h"
#include "pass/mesh_preprocessor.h"
#include "render_graph.h"
#include "scene/scene.h"
#include "utils/types.h"

namespace vernon::render {

class RenderSystem : public SystemBase {
public:
    RenderSystem(Scene *scene);

    void update() override;

    template <typename RenderPassType, typename... Args> RenderPassType *buildRenderPass(Args &&...args) {
        return render_graph_.buildPass<RenderPassType>(std::forward<Args>(args)...);
    }

    void addDependency(render::RenderPass *depender, render::RenderPass *dependee) {
        render_graph_.addDependency(depender, dependee);
    }

    void registerRenderer(Renderer *renderer);

    MeshPreProcessor &preprocessor() { return preprocessor_; }

private:
    void prolog();

    Scene *scene_;

    SurfaceMeshRenderer *renderer_;
    MeshPreProcessor preprocessor_;
    std::vector<Renderer *> renderers_;

    RenderGraph render_graph_;

    u32 last_visible_version_{0};
};

} // namespace vernon::render

#endif

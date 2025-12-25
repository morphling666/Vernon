#ifndef VERNON_RENDER_SYSTEM_H
#define VERNON_RENDER_SYSTEM_H

#include "arch/ecs/system.h"
#include "render_graph.h"
#include "scene/component/primitive.h"
#include "scene/scene.h"
#include "utils/types.h"
#include <unordered_map>
#include <vector>

namespace vernon::render {

struct InstanceData {
    std::unordered_map<render::MaterialId, std::vector<Eigen::Matrix4f>> transform;
    std::unordered_map<render::MaterialId, std::vector<Primitive3f *>> instance;
    usize version{0};
};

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
    /// \brief collect instance and bind stream
    void prolog();

    void collectInstanceData(const Primitive3f *comp);

    Scene *scene_;

    SurfaceMeshPass *mesh_pass_;

    RenderGraph render_graph_;

    InstanceData instance_data_;
};

} // namespace vernon::render

#endif
#ifndef FORWARD_SHADING_H
#define FORWARD_SHADING_H

#include "csm.h"
#include "render_group.h"

namespace vernon {
namespace render {

class ForwardPass : public RenderPass {
public:
    // light mvp and shadow map as inputs
    ForwardPass(RenderContext *ctx, SurfaceMeshInstanceRenderer *renderer, const utils::Port &light_mvp = utils::Port(),
                const utils::Port &shadow_map = utils::Port());
    void render() override;

private:
    void sortTransparent();
    void renderFace(MaterialRenderGroup &group);
    void renderMaterialFace(Shader &shader, RenderCommandEmitter &emitter, const std::vector<StreamBufferObject> &bos,
                            usize instance_count);
    RenderContext *context_{nullptr};
    SurfaceMeshInstanceRenderer *renderer_{nullptr};
    // render opaque faces groups first, then transparent faces groups
    std::map<float, render::MaterialId> sorted_transparent_groups_;

    const std::vector<Eigen::Matrix4f> *lightMVP_{nullptr};
    const std::vector<render::Texture2D> *shadow_map_{nullptr};
};

} // namespace render
} // namespace vernon

#endif
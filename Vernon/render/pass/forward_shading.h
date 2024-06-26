#ifndef FORWARD_SHADING_H
#define FORWARD_SHADING_H

#include "csm.h"
#include "mesh_pass.h"

namespace Vernon {
namespace Render {

/// \brief forward shading, shadow_pass + shading_pass
class ForwardShading : public RenderPass {
public:
    ForwardShading(RenderContext *ctx, const std::shared_ptr<DirectionalLight> &light);
    void update() override;
    void render(Scene *scene) override;
    const Texture2D &shadowTexture() const { return shadow_pass->getShadowTexture(0); }

protected:
    std::shared_ptr<CascadedShadowMapPass> shadow_pass;
    std::shared_ptr<SurfaceMeshPass> mesh_pass;
    RenderContext *context;
};

} // namespace Render
} // namespace Vernon

#endif
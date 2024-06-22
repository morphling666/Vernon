#ifndef FORWARD_SHADING_H
#define FORWARD_SHADING_H

#include "csm.h"
#include "mesh_pass.h"

namespace Vernon {
namespace Render {

/// \brief forward shading, shadow_pass + shading_pass
class ForwardShading : public RenderPass {
public:
    ForwardShading(RenderContext *ctx);
    void update() override;
    void render(Scene *scene) override;

protected:
    // not prepare, disable first
    // CascadedShadowMapPass shadow_pass;
    SurfaceMeshPass shading_pass;
    RenderContext *context;
};

} // namespace Render
} // namespace Vernon

#endif
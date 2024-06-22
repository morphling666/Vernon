#ifndef DEFERRED_SHADING_H
#define DEFERRED_SHADING_H

#include "render/framebuffer.h"
#include "render/render_graph.h"

namespace Vernon {
namespace Render {

// Deferred Shading: GeometryPass->LightingPass->TransparentPass

/// \brief geomerty pass (produce GBuffer)
class GeometryPass : public RenderPass {
public:
    GeometryPass(RenderContext *ctx) : GeometryPass("Geometry Pass", ctx) {}
    GeometryPass(const std::string_view &name, RenderContext *ctx);
    void update() override;
    void render(Scene *scene) override;

protected:
    FrameBuffer gbuffer;
    Shader shader;
    RenderContext *context;
};

// /// \brief lighing pass (produce GBuffer)
// class LightingPass : public RenderPass {
// public:
//     LightingPass(const std::string_view &name, int width, int height, int slice = 1);
//     void render(Scene *scene) override;
//     // GLuint getShadowTexture(int slice_id) { return shadow_texture[slice_id]; }

// protected:
//     FrameBuffer gbuffer;
//     Shader shader;
// };

// /// \brief lighing pass (produce GBuffer)
// class TransparentPass : public RenderPass {
// public:
//     TransparentPass(const std::string_view &name, int width, int height, int slice = 1);
//     void render(Scene *scene) override;
//     // GLuint getShadowTexture(int slice_id) { return shadow_texture[slice_id]; }

// protected:
//     FrameBuffer gbuffer;
//     Shader shader;
// };

} // namespace Render
} // namespace Vernon

#endif
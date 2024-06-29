#ifndef DEFERRED_SHADING_H
#define DEFERRED_SHADING_H

#include "csm.h"
#include "mesh_pass.h"

namespace Vernon {
namespace Render {

// Deferred Shading: GeometryPass->LightingPass->TransparentPass

/// \brief geomerty pass (produce GBuffer)
class GeometryPass : public RenderPass {
public:
    GeometryPass(RenderContext *ctx, const std::shared_ptr<CascadedShadowMapPass> &shadow_pass,
                 const std::shared_ptr<SurfaceMeshPass> &mesh_pass);
    const Texture2D &positionTexture() const;
    const Texture2D &normalTexture() const;
    const Texture2D &visibilityTexture() const;
    const Texture2D &depthTexture() const;
    const Texture2D &albedoTexture() const;
    const FrameBuffer &gBuffer() const { return gbuffer; }
    void resize(int width, int height);
    void update() override;
    void render(Scene *scene) override;

protected:
    FrameBuffer gbuffer;
    Shader shader;
    std::shared_ptr<SurfaceMeshPass> mesh_pass;
    std::shared_ptr<CascadedShadowMapPass> shadow_pass;
    RenderContext *context;
};

/// \brief lighing pass (produce stencil buffer)
class LightingPass : public RenderPass {
public:
    LightingPass(RenderContext *ctx, const std::shared_ptr<GeometryPass> &gpass,
                 const FrameBuffer &shading_framebuffer);
    void update() override;
    void render(Scene *scene) override;
    // GLuint getShadowTexture(int slice_id) { return shadow_texture[slice_id]; }

protected:
    void derferredLightShading(int light_index);
    void directionalLightShading(const std::shared_ptr<DirectionalLight> &light);
    std::shared_ptr<GeometryPass> geometry_pass;
    const FrameBuffer &shading_framebuffer;
    // RenderGroup light_render_group;
    std::vector<std::shared_ptr<Light>> derferred_lights;
    std::vector<RenderGroup> light_render_group;
    std::vector<std::shared_ptr<DirectionalLight>> dir_lights;
    Shader stencil_shader;
    Shader shader;
    Shader dir_light_shader;
    RenderContext *context;
};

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
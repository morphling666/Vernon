#ifndef CSM_RENDER_PASS
#define CSM_RENDER_PASS

// #include "mesh_pass.h"
#include "render/framebuffer.h"
#include "render/light/light.h"
#include "render_group.h"

namespace vernon {
namespace render {

class CascadedShadowMapPass : public RenderPass {
public:
    CascadedShadowMapPass(RenderContext *ctx, const std::shared_ptr<SurfaceMeshPass> &pass,
                          const std::shared_ptr<DirectionalLight> &light, int width, int height, int slice = 1);
    void render() override;

    const Texture2D &getShadowTexture(int slice_id) const;
    std::shared_ptr<DirectionalLight> light() const { return sun_light; }
    const Eigen::Matrix4f &lightVP(int slice_id) const { return light_VP[slice_id]; }

protected:
    void updateLightVP();

    int resolution_width;
    int resolution_height;
    int cascaded_slice;
    FrameBuffer _framebuffer;
    Shader shader;
    std::vector<render::Texture2D> shadow_texture;
    std::vector<float> cascaded_z_far;
    std::vector<Eigen::Matrix4f> light_VP;
    RenderContext *context;
    // avoid too much light, just assume sun light
    std::shared_ptr<DirectionalLight> sun_light;
    std::shared_ptr<SurfaceMeshPass> mesh_pass;
};

class ShadowMapPass : public RenderPass {
public:
    ShadowMapPass(RenderContext *ctx, DirectionalLight *light, SurfaceMeshPass *manager, int width, int height,
                  int slice = 1);
    void render() override;

    const Texture2D &getShadowTexture(int slice_id) const;
    DirectionalLight *light() const { return sun_light; }
    const Eigen::Matrix4f &lightVP(int slice_id) const { return light_VP[slice_id]; }
    const utils::Port &lightVPPort() const { return *outputs().begin(); }
    const utils::Port &shadowMapPort() const { return *std::next(outputs().begin(), 1); }

protected:
    void updateLightVP();
    void renderShadowMap(MaterialRenderGroup &group);

    int resolution_width;
    int resolution_height;
    int cascaded_slice;
    FrameBuffer _framebuffer;
    Shader shader;
    std::vector<render::Texture2D> shadow_texture;
    std::vector<float> cascaded_z_far;
    std::vector<Eigen::Matrix4f> light_VP;
    RenderContext *context;
    // avoid too much light, just assume sun light
    DirectionalLight *sun_light;
    SurfaceMeshPass *mesh_manager;
};

} // namespace render
} // namespace vernon

#endif
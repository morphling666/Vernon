#ifndef CSM_RENDER_PASS
#define CSM_RENDER_PASS

#include "mesh_preprocessor.h"
#include "render/light/light.h"
#include "render/render_pass.h"
#include "render/render_target_scope.h"
#include "render_group.h"

namespace vernon {
namespace render {

class CascadedShadowMapPass : public RenderPass {
public:
    CascadedShadowMapPass(RenderContext *ctx, const std::shared_ptr<SurfaceMeshRenderer> &renderer,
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
    RenderTarget _target;
    Shader shader;
    std::vector<render::Texture2D> shadow_texture;
    std::vector<float> cascaded_z_far;
    std::vector<Eigen::Matrix4f> light_VP;
    RenderContext *context;
    // avoid too much light, just assume sun light
    std::shared_ptr<DirectionalLight> sun_light;
    std::shared_ptr<SurfaceMeshRenderer> renderer_;
};

class ShadowMapPass : public RenderPass {
public:
    ShadowMapPass(RenderContext *ctx, DirectionalLight *light, MeshPreProcessor *preprocessor, i32 width, i32 height,
                  i32 slice = 1);
    void render() override;

    const Texture2D &getShadowTexture(i32 slice_id) const;
    DirectionalLight *light() const { return sun_light_; }
    const Eigen::Matrix4f &lightVP(i32 slice_id) const { return light_VP_[slice_id]; }
    const utils::Port &lightVPPort() const { return *outputs().begin(); }
    const utils::Port &shadowMapPort() const { return *std::next(outputs().begin(), 1); }

private:
    void updateLightVP();
    void renderShadowBatch(const DrawBatch &batch);

    i32 resolution_width_;
    i32 resolution_height_;
    i32 cascaded_slice_;
    RenderTarget target_;
    Shader shader_;
    std::vector<render::Texture2D> shadow_texture_;
    std::vector<float> cascaded_z_far_;
    std::vector<Eigen::Matrix4f> light_VP_;
    RenderContext *context_;
    DirectionalLight *sun_light_;
    MeshPreProcessor *preprocessor_;
};

} // namespace render
} // namespace vernon

#endif

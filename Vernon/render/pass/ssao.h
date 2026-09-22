#ifndef SSAO_H
#define SSAO_H

#include "deferred_shading.h"

namespace vernon {
namespace render {

/// \brief screen-space ambient occlution
class SSAOPass : public RenderPass {
public:
    SSAOPass(RenderContext *ctx, const std::shared_ptr<GeometryPass> &gpass);
    void resize(int width, int height);
    void render() override;
    const Texture2D &ssaoTexture() const { return ssao_target.color(0); }
    const Texture2D &ssaoBlurTexture() const { return ssao_blur_target.color(0); }

protected:
    std::shared_ptr<GeometryPass> geometry_pass;
    RenderContext *context;
    size_t ssao_sample_num;
    size_t noise_sample_num;
    RenderTarget ssao_target;
    RenderTarget ssao_blur_target;
    Texture2D noise_texture;
    Shader ssao_shader;
    Shader ssao_blur_shader;
    Shader light_shader;
    std::vector<Eigen::Vector3f> ssao_kernel;
    std::vector<float> ssao_noise;
};

} // namespace render
} // namespace vernon

#endif

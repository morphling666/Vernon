#ifndef SSAO_H
#define SSAO_H

#include "render/framebuffer.h"
#include "render/render_graph.h"

namespace Vernon {
namespace Render {

/// \brief screen-space ambient occlution
class SSAOPass : public RenderPass {
public:
    SSAOPass(int width, int height);
    void update();

protected:
    void renderQuad();
    GLuint quad_vao;
    size_t ssao_sample_num;
    size_t noise_sample_num;
    FrameBuffer ssao_fb;
    FrameBuffer ssao_blur_fb;
    Texture2D noise_texture;
    Shader ssao_shader;
    Shader ssao_blur_shader;
    std::vector<Eigen::Vector3f> ssao_kernel;
    std::vector<Eigen::Vector3f> ssao_noise;
};

} // namespace Render
} // namespace Vernon

#endif
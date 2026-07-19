#include "ssao.h"
#include "env.h"
#include "logger/logger.h"
#include "scene/scene.h"

#include <random>

namespace vernon {
namespace render {

SSAOPass::SSAOPass(RenderContext *ctx, const std::shared_ptr<GeometryPass> &gpass)
    : RenderPass("SSAO Pass"), geometry_pass(gpass), context(ctx), ssao_sample_num(64), noise_sample_num(16) {
    ssao_shader.shaderInit(vernon_base_dir + "Vernon/shaders/ssao/ssao.vert",
                           vernon_base_dir + "Vernon/shaders/ssao/ssao.frag");
    ssao_blur_shader.shaderInit(vernon_base_dir + "Vernon/shaders/ssao/ssao.vert",
                                vernon_base_dir + "Vernon/shaders/ssao/ssao_blur.frag");

    light_shader.shaderInit(vernon_base_dir + "Vernon/shaders/ssao/ssao.vert",
                            vernon_base_dir + "Vernon/shaders/ssao/ssao_light.frag");

    int width = geometry_pass->gBuffer().width();
    int height = geometry_pass->gBuffer().height();

    Texture2DDescriptor ssao_descriptor;
    ssao_descriptor.size = {static_cast<u32>(width), static_cast<u32>(height)};
    ssao_descriptor.format = TextureFormat::R;
    ssao_descriptor.pixel_format = TexturePixelFormat::R;
    ssao_descriptor.data_type = TextureDataType::Float32;
    ssao_descriptor.sampler.min_filter = TextureFilterMode::Nearest;
    ssao_descriptor.sampler.mag_filter = TextureFilterMode::Nearest;
    ssao_fb.attachTexture(ssao_descriptor, GL_COLOR_ATTACHMENT0).build();
    ssao_blur_fb.attachTexture(ssao_descriptor, GL_COLOR_ATTACHMENT0).build();

    std::uniform_real_distribution<GLfloat> random_float(0.0, 1.0); // generates random floats between 0.0 and 1.0
    std::default_random_engine generator;
    for (size_t i = 0; i < ssao_sample_num; ++i) {
        // x, y will be (-1, 1), z will be (0, 1)
        Eigen::Vector3f sample(random_float(generator) * 2.0 - 1.0, random_float(generator) * 2.0 - 1.0,
                               random_float(generator));
        sample.normalize();
        sample *= random_float(generator);
        float scale = float(i) / ssao_sample_num;

        // scale samples s.t. they're more aligned to center of kernel
        scale = utils::lerp(0.1f, 1.0f, scale * scale);
        sample *= scale;
        ssao_kernel.push_back(sample);
    }

    // generate noise texture
    // ----------------------
    for (size_t i = 0; i < noise_sample_num; i++) {
        Eigen::Vector3f noise(random_float(generator) * 2.0 - 1.0, random_float(generator) * 2.0 - 1.0,
                              0.0f); // rotate around z-axis (in tangent space)
        // ssao_noise.push_back(noise);
        ssao_noise.push_back(noise[0]);
        ssao_noise.push_back(noise[1]);
        ssao_noise.push_back(noise[2]);
    }
    Texture2DDescriptor noise_descriptor;
    noise_descriptor.size = {4, 4};
    noise_descriptor.format = TextureFormat::RGBA32F;
    noise_descriptor.pixel_format = TexturePixelFormat::RGB;
    noise_descriptor.data_type = TextureDataType::Float32;
    noise_descriptor.sampler.min_filter = TextureFilterMode::Nearest;
    noise_descriptor.sampler.mag_filter = TextureFilterMode::Nearest;
    noise_texture.createTexture(noise_descriptor, ssao_noise.data());
}

void SSAOPass::resize(int width, int height) {
    ssao_fb.resize(width, height);
    ssao_blur_fb.resize(width, height);
}

void SSAOPass::render() {
    Scene *scene = context->scene;
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    Eigen::Vector2f noise_scale((float)scene->width() / 4.0, (float)scene->height() / 4.0);
    // 2. generate SSAO texture
    // ------------------------
    VernonOpenGLBackend.glViewport(0, 0, ssao_fb.width(), ssao_fb.height());
    ssao_fb.bind();
    VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT);
    ssao_shader.shaderBind();
    // Send kernel + rotation
    for (unsigned int i = 0; i < 64; ++i) {
        ssao_shader.SetUniformLocation(ssao_kernel[i].data(), UniformType::Vector3, 1, utils::format("samples[{}]", i));
    }
    ssao_shader.SetUniformLocation(camera->projection().data(), UniformType::Matrix4, 1, "projection");
    ssao_shader.SetUniformLocation(camera->view().data(), UniformType::Matrix4, 1, "view");
    ssao_shader.SetUniformLocation(noise_scale.data(), UniformType::Vector2, 1, "noiseScale");

    int pos_sampler = ssao_shader.allocateSamplerID();
    ssao_shader.SetUniformLocation(&pos_sampler, UniformType::Sampler2D, 1, "positionMap");
    geometry_pass->positionTexture().bindTexture(GL_TEXTURE0 + pos_sampler);

    int depth_sampler = ssao_shader.allocateSamplerID();
    ssao_shader.SetUniformLocation(&depth_sampler, UniformType::Sampler2D, 1, "depthMap");
    geometry_pass->depthTexture().bindTexture(GL_TEXTURE0 + depth_sampler);

    int normal_sampler = ssao_shader.allocateSamplerID();
    ssao_shader.SetUniformLocation(&normal_sampler, UniformType::Sampler2D, 1, "normalMap");
    geometry_pass->normalTexture().bindTexture(GL_TEXTURE0 + normal_sampler);

    int noise_sampler = ssao_shader.allocateSamplerID();
    ssao_shader.SetUniformLocation(&noise_sampler, UniformType::Sampler2D, 1, "noiseMap");
    noise_texture.bindTexture(GL_TEXTURE0 + noise_sampler);
    // render quad
    renderQuad();
    ssao_shader.shaderRelease();
    ssao_fb.unbind();

    // 3. blur SSAO texture to remove noise
    // ------------------------------------
    VernonOpenGLBackend.glViewport(0, 0, ssao_blur_fb.width(), ssao_blur_fb.height());
    ssao_blur_fb.bind();
    VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT);
    ssao_blur_shader.shaderBind();
    int ssao_color_sampler = ssao_shader.allocateSamplerID();
    ssao_blur_shader.SetUniformLocation(&ssao_color_sampler, UniformType::Sampler2D, 1, "ssaoInput");
    ssao_fb.texture(GL_COLOR_ATTACHMENT0).bindTexture(GL_TEXTURE0 + ssao_color_sampler);
    // render quad
    renderQuad();
    ssao_blur_shader.shaderRelease();
    ssao_blur_fb.unbind();

    // 4. lighting pass: traditional deferred Blinn-Phong lighting with added screen-space ambient occlusion
    // -----------------------------------------------------------------------------------------------------
    // glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    // light_shader.shaderBind();
    // // send light relevant uniforms
    // renderQuad();
    // light_shader.shaderRelease();
}

} // namespace render
} // namespace vernon
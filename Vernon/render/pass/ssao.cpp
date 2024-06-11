#include "ssao.h"
#include "env.h"

namespace Vernon {
namespace Render {

SSAOPass::SSAOPass(int width, int height)
    : RenderPass("ssao pass"), quad_vao(0), ssao_sample_num(64), noise_sample_num(16) {
    ssao_shader.shaderInit(vernon_base_dir + "shader/ssao/ssao.vert", vernon_base_dir + "shader/ssao/ssao.frag");
    ssao_blur_shader.shaderInit(vernon_base_dir + "shader/ssao/ssao.vert",
                                vernon_base_dir + "shader/ssao/ssao_blur.frag");

    GLTexImage2D tex_img;
    tex_img.internalformat = GL_RED;
    tex_img.size = {width, height};
    tex_img.format = GL_RED;
    tex_img.type = GL_FLOAT;
    ssao_fb.attachTexture(tex_img, GL_COLOR_ATTACHMENT0).build();
    ssao_blur_fb.attachTexture(tex_img, GL_COLOR_ATTACHMENT0).build();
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
        scale = Utils::lerp(0.1f, 1.0f, scale * scale);
        sample *= scale;
        ssao_kernel.push_back(sample);
    }

    // generate noise texture
    // ----------------------
    for (size_t i = 0; i < noise_sample_num; i++) {
        Eigen::Vector3f noise(random_float(generator) * 2.0 - 1.0, random_float(generator) * 2.0 - 1.0,
                              0.0f); // rotate around z-axis (in tangent space)
        ssao_noise.push_back(noise);
    }
    GLTexImage2D noise_img;
    noise_img.size = {4, 4};
    noise_img.internalformat = GL_RGBA32F;
    noise_img.format = GL_RGB;
    noise_img.type = GL_FLOAT;
    // noise_texture.createTexture(noise_img, &ssao_noise[0]);
}

void SSAOPass::renderQuad() {
    if (quad_vao == 0) {
        float quad_vertices[] = {
            // positions        // texture Coords
            -1.0f, 1.0f, 0.0f, 0.0f, 1.0f, -1.0f, -1.0f, 0.0f, 0.0f, 0.0f,
            1.0f,  1.0f, 0.0f, 1.0f, 1.0f, 1.0f,  -1.0f, 0.0f, 1.0f, 0.0f,
        };
        // setup plane VAO
        VernonOpenGLBackend.glGenVertexArrays(1, &quad_vao);
        VernonOpenGLBackend.glGenBuffers(1, &quad_vao);
        VernonOpenGLBackend.glBindVertexArray(quad_vao);
        VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, quad_vao);
        VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, sizeof(quad_vertices), &quad_vertices, GL_STATIC_DRAW);
        VernonOpenGLBackend, glEnableVertexAttribArray(0);
        VernonOpenGLBackend.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (void *)0);
        VernonOpenGLBackend.glEnableVertexAttribArray(1);
        VernonOpenGLBackend.glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 5 * sizeof(float),
                                                  (void *)(3 * sizeof(float)));
    }
    VernonOpenGLBackend.glBindVertexArray(quad_vao);
    VernonOpenGLBackend.glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    VernonOpenGLBackend.glBindVertexArray(0);
}

void SSAOPass::update() {
    // 2. generate SSAO texture
    // ------------------------
    ssao_fb.bind();
    VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT);
    ssao_shader.shaderBind();
    // Send kernel + rotation
    for (unsigned int i = 0; i < 64; ++i) {
        ssao_shader.SetUniformLocation(ssao_kernel[i].data(), VECTOR3, 1, "samples[" + std::to_string(i) + "]");
    }
    // ssao_shader.SetUniformLocation(projection.data(), MATRIX4x4, 1, "projection");
    // int pos_sampler = ssao_shader.allocateSamplerID();
    // ssao_shader.SetUniformLocation(&pos_sampler, SAMPLER2D, 1, "position_tex");
    // ssao_fb.texture().bindTexture(GL_TEXTURE0 + pos_sampler);

    // int normal_sampler = ssao_shader.allocateSamplerID();
    // ssao_shader.SetUniformLocation(&normal_sampler, SAMPLER2D, 1, "normal_tex");
    // ssao_fb.texture().bindTexture(GL_TEXTURE0 + normal_sampler);

    // int noise_sampler = ssao_shader.allocateSamplerID();
    // ssao_shader.SetUniformLocation(&noise_sampler, SAMPLER2D, 1, "noise_tex");
    // ssao_fb.texture().bindTexture(GL_TEXTURE0 + noise_sampler);
    // render quad
    renderQuad();
    ssao_shader.shaderRelease();
    ssao_fb.unbind();

    // 3. blur SSAO texture to remove noise
    // ------------------------------------
    ssao_blur_fb.bind();
    VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT);
    ssao_blur_shader.shaderBind();
    int ssao_color_sampler = ssao_shader.allocateSamplerID();
    ssao_blur_shader.SetUniformLocation(&ssao_color_sampler, SAMPLER2D, 1, "ssao_color");
    // ssao_blur_fb.texture().bindTexture(GL_TEXTURE0 + ssao_color_sampler);
    // render quad
    renderQuad();
    ssao_blur_shader.shaderRelease();
    ssao_blur_fb.unbind();
}

} // namespace Render
} // namespace Vernon
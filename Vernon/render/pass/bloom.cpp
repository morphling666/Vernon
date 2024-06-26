#include "bloom.h"
#include "env.h"
#include "logger/logger.h"
#include "scene/assets.h"

namespace Vernon {
namespace Render {

BloomPass::BloomPass(int width, int height, int mip_level)
    : RenderPass("Bloom Pass"), _width(width), _height(height), karis_average_on_downsample(true), exposure(1.0),
      bloom_filter_radius(0.005), _framebuffer(width, height) {
    bloom_shader.shaderInit(vernon_base_dir + "shaders/bloom/bloom.vert", vernon_base_dir + "shaders/bloom/bloom.frag");
    downsample_shader.shaderInit(vernon_base_dir + "shaders/bloom/downsample.vert",
                                 vernon_base_dir + "shaders/bloom/downsample.frag");
    upsample_shader.shaderInit(vernon_base_dir + "shaders/bloom/upsample.vert",
                               vernon_base_dir + "shaders/bloom/upsample.frag");

    Eigen::Vector2f mip_size(width, height);
    Eigen::Vector2i mip_int_size(width, height);

    std::vector<GLTextureParameter> params = {{GL_TEXTURE_MIN_FILTER, GL_LINEAR},
                                              {GL_TEXTURE_MAG_FILTER, GL_LINEAR},
                                              {GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE},
                                              {GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE}};
    for (int i = 0; i < mip_level; i++) {
        BloomMip mip;

        mip_size *= 0.5;
        mip_int_size /= 2;

        mip.size = mip_size;
        mip.int_size = mip_int_size;

        GLTexImage2D tex_image;
        tex_image.size = {(int)mip_size.x(), (int)mip_size.y()};
        tex_image.internalformat = GL_R11F_G11F_B10F;
        tex_image.type = GL_FLOAT;
        tex_image.format = GL_RGB;
        if (i == 0) {
            // first mip bind to framebuffer
            _framebuffer.attachTexture(tex_image, params, GL_COLOR_ATTACHMENT0);
            mip.texture = _framebuffer.texture(GL_COLOR_ATTACHMENT0);
        } else {
            mip.texture.createTexture(tex_image, params);
        }

        Utils::println("Create bloom mip x={}, y={}", mip_int_size.x(), mip_int_size.y());
        mip_chain.emplace_back(mip);
    }
    _framebuffer.build();
}

void BloomPass::resize(int width, int height) {
    if (_width == width && _height == height) {
        return;
    }
    Eigen::Vector2f mip_size(width, height);
    Eigen::Vector2i mip_int_size(width, height);

    std::vector<GLTextureParameter> params = {{GL_TEXTURE_MIN_FILTER, GL_LINEAR},
                                              {GL_TEXTURE_MAG_FILTER, GL_LINEAR},
                                              {GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE},
                                              {GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE}};
    int mip_level = mip_chain.size();
    for (int i = 0; i < mip_level; i++) {
        BloomMip mip;

        mip_size *= 0.5;
        mip_int_size /= 2;

        mip.size = mip_size;
        mip.int_size = mip_int_size;

        GLTexImage2D tex_image;
        tex_image.size = {(int)mip_size.x(), (int)mip_size.y()};
        tex_image.internalformat = GL_R11F_G11F_B10F;
        tex_image.type = GL_FLOAT;
        tex_image.format = GL_RGB;
        if (i == 0) {
            // first mip bind to framebuffer
            _framebuffer.resize((int)mip_size.x(), (int)mip_size.y());
            mip.texture = _framebuffer.texture(GL_COLOR_ATTACHMENT0);
        } else {
            mip.texture.createTexture(tex_image, params);
        }

        Utils::println("resize bloom mip x={}, y={}", mip_int_size.x(), mip_int_size.y());
        mip_chain[i] = mip;
    }
}

void BloomPass::renderQuad() {
    GLuint quad_vao;
    GLuint quad_vbo;
    float quadVertices[] = {
        // positions        // texture Coords
        -1.0f, 1.0f, 0.0f, 0.0f, 1.0f, -1.0f, -1.0f, 0.0f, 0.0f, 0.0f,
        1.0f,  1.0f, 0.0f, 1.0f, 1.0f, 1.0f,  -1.0f, 0.0f, 1.0f, 0.0f,
    };
    // setup plane VAO
    glGenVertexArrays(1, &quad_vao);
    glGenBuffers(1, &quad_vbo);
    glBindVertexArray(quad_vao);
    glBindBuffer(GL_ARRAY_BUFFER, quad_vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(quadVertices), &quadVertices, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (void *)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (void *)(3 * sizeof(float)));
    glBindVertexArray(quad_vao);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    glBindVertexArray(0);

    glDeleteVertexArrays(1, &quad_vao);
    glDeleteBuffers(1, &quad_vbo);
}

void BloomPass::update() {}

void BloomPass::renderDownsamples(const Texture2D &src_texture) {

    downsample_shader.shaderBind();
    Eigen::Vector2f src_viewport_size(_width, _height);
    downsample_shader.SetUniformLocation(src_viewport_size.data(), VECTOR2, 1, "srcResolution");
    if (karis_average_on_downsample) {
        int level = 0;
        downsample_shader.SetUniformLocation(&level, SCALAR_INT, 1, "mipLevel");
    }

    // Bind srcTexture (HDR color buffer) as initial texture input
    int src_sampler = downsample_shader.allocateSamplerID();
    downsample_shader.SetUniformLocation(&src_sampler, SAMPLER2D, 1, "srcTexture");
    src_texture.bindTexture(GL_TEXTURE0 + src_sampler);

    // Progressively downsample through the mip chain
    for (size_t i = 0; i < mip_chain.size(); i++) {
        const BloomMip &mip = mip_chain[i];
        glViewport(0, 0, mip.size.x(), mip.size.y());
        _framebuffer.bindWithTexture(mip.texture, GL_COLOR_ATTACHMENT0);
        VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT);
        // Render screen-filled quad of resolution of current mip
        renderQuad();

        // Set current mip resolution as srcResolution for next iteration
        downsample_shader.SetUniformLocation(mip.size.data(), VECTOR2, 1, "srcResolution");
        // Set current mip as texture input for next iteration
        mip.texture.bindTexture(GL_TEXTURE0 + src_sampler);
        // Disable Karis average for consequent downsamples
        if (i == 0) {
            int level = 1;
            downsample_shader.SetUniformLocation(&level, SCALAR_INT, 1, "mipLevel");
        }
        _framebuffer.unbind();
    }
    downsample_shader.shaderRelease();
}

void BloomPass::renderUpsamples(float filter_radius) {
    upsample_shader.shaderBind();
    upsample_shader.SetUniformLocation(&filter_radius, SCALAR_FLOAT, 1, "filterRadius");

    // Enable additive blending
    VernonOpenGLBackend.glEnable(GL_BLEND);
    VernonOpenGLBackend.glBlendFunc(GL_ONE, GL_ONE);
    glBlendEquation(GL_FUNC_ADD);

    int sampler = upsample_shader.allocateSamplerID();
    upsample_shader.SetUniformLocation(&sampler, SAMPLER2D, 1, "srcTexture");
    for (int i = (int)mip_chain.size() - 1; i > 0; --i) {
        const BloomMip &mip = mip_chain[i];
        const BloomMip &next_mip = mip_chain[i - 1];

        // Bind viewport and texture from where to read
        mip.texture.bindTexture(GL_TEXTURE0 + sampler);

        // Set framebuffer render target (we write to this texture)
        VernonOpenGLBackend.glViewport(0, 0, next_mip.size.x(), next_mip.size.y());
        _framebuffer.bindWithTexture(next_mip.texture, GL_COLOR_ATTACHMENT0);
        VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT);
        // Render screen-filled quad of resolution of current mip
        renderQuad();

        _framebuffer.unbind();
    }

    // Disable additive blending
    // glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    // VernonOpenGLBackend.glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDisable(GL_BLEND);
    upsample_shader.shaderRelease();
}

void BloomPass::renderBloomTexture(const Texture2D &src_texture, float filter_radius) {
    _framebuffer.bind();

    renderDownsamples(src_texture);
    renderUpsamples(filter_radius);

    _framebuffer.unbind();
    // Restore viewport
    // glViewport(0, 0, _width, _height);
}

void BloomPass::render(Scene *scene) {
    const FrameBuffer &default_framebuffer = scene->framebuffer();
    renderBloomTexture(default_framebuffer.texture(GL_COLOR_ATTACHMENT1), bloom_filter_radius);

    VernonOpenGLBackend.glViewport(0, 0, default_framebuffer.width(), default_framebuffer.height());
    default_framebuffer.bind();

    // VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    bloom_shader.shaderBind();

    int color_sampler = bloom_shader.allocateSamplerID();
    bloom_shader.SetUniformLocation(&color_sampler, SAMPLER2D, 1, "scene");
    default_framebuffer.texture(GL_COLOR_ATTACHMENT0).bindTexture(GL_TEXTURE0 + color_sampler);

    int bloom_sampler = bloom_shader.allocateSamplerID();
    bloom_shader.SetUniformLocation(&bloom_sampler, SAMPLER2D, 1, "bloomBlur");
    bloomTexture().bindTexture(GL_TEXTURE0 + bloom_sampler);

    bloom_shader.SetUniformLocation(&exposure, SCALAR_FLOAT, 1, "exposure");
    renderQuad();

    bloom_shader.shaderRelease();
    default_framebuffer.unbind();
}

const Texture2D &BloomPass::bloomMipTexture(int index) const {
    int size = (int)mip_chain.size();
    return mip_chain[(index > size - 1) ? size - 1 : (index < 0) ? 0 : index].texture;
}

} // namespace Render
} // namespace Vernon
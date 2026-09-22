#include "bloom.h"
#include "backends/OpenGL/opengl_impl.h"
#include "backends/runtime.h"
#include "env.h"
#include "logger/logger.h"
#include "scene/scene.h"

namespace vernon {
namespace render {

BloomPass::BloomPass(RenderContext *ctx, int width, int height, int mip_level)
    : RenderPass("Bloom Pass"), _width(width), _height(height), context(ctx), karis_average_on_downsample(true),
      exposure(1.0), bloom_filter_radius(0.005) {
    bloom_shader.shaderInit(vernon_base_dir + "Vernon/shaders/bloom/bloom.vert",
                            vernon_base_dir + "Vernon/shaders/bloom/bloom.frag");
    downsample_shader.shaderInit(vernon_base_dir + "Vernon/shaders/bloom/downsample.vert",
                                 vernon_base_dir + "Vernon/shaders/bloom/downsample.frag");
    upsample_shader.shaderInit(vernon_base_dir + "Vernon/shaders/bloom/upsample.vert",
                               vernon_base_dir + "Vernon/shaders/bloom/upsample.frag");

    Eigen::Vector2f mip_size(width, height);
    Eigen::Vector2i mip_int_size(width, height);

    Texture2DDescriptor descriptor;
    descriptor.format = TextureFormat::R11G11B10Float;
    descriptor.usage = TextureUsage::Sampled | TextureUsage::ColorAttachment;
    SamplerDescriptor2D sampler;
    sampler.address_modes = {SamplerAddressMode::ClampToEdge, SamplerAddressMode::ClampToEdge};
    for (int i = 0; i < mip_level; i++) {
        BloomMip mip;

        mip_size *= 0.5;
        mip_int_size /= 2;

        mip.size = mip_size;
        mip.int_size = mip_int_size;

        descriptor.size = {static_cast<u32>(mip_size.x()), static_cast<u32>(mip_size.y())};
        mip.texture.createTexture(descriptor, sampler);

        utils::println("Create bloom mip x={}, y={}", mip_int_size.x(), mip_int_size.y());
        mip_chain.emplace_back(mip);
    }
}

void BloomPass::resize(int width, int height) {
    if (_width == width && _height == height) {
        return;
    }
    Eigen::Vector2f mip_size(width, height);
    Eigen::Vector2i mip_int_size(width, height);

    Texture2DDescriptor descriptor;
    descriptor.format = TextureFormat::R11G11B10Float;
    descriptor.usage = TextureUsage::Sampled | TextureUsage::ColorAttachment;
    SamplerDescriptor2D sampler;
    sampler.address_modes = {SamplerAddressMode::ClampToEdge, SamplerAddressMode::ClampToEdge};
    int mip_level = mip_chain.size();
    for (int i = 0; i < mip_level; i++) {
        BloomMip mip;

        mip_size *= 0.5;
        mip_int_size /= 2;

        mip.size = mip_size;
        mip.int_size = mip_int_size;

        descriptor.size = {static_cast<u32>(mip_size.x()), static_cast<u32>(mip_size.y())};
        mip.texture.createTexture(descriptor, sampler);

        utils::println("resize bloom mip x={}, y={}", mip_int_size.x(), mip_int_size.y());
        mip_chain[i] = mip;
    }
}

void BloomPass::renderDownsamples(const Texture2D &src_texture) {

    downsample_shader.shaderBind();
    Eigen::Vector2f src_viewport_size(_width, _height);
    downsample_shader.SetUniformLocation(src_viewport_size.data(), UniformType::Vector2, 1, "srcResolution");
    if (karis_average_on_downsample) {
        int level = 0;
        downsample_shader.SetUniformLocation(&level, UniformType::Int, 1, "mipLevel");
    }

    // Bind srcTexture (HDR color buffer) as initial texture input
    int src_sampler = downsample_shader.allocateSamplerID();
    downsample_shader.SetUniformLocation(&src_sampler, UniformType::Sampler2D, 1, "srcTexture");
    src_texture.bindTexture(GL_TEXTURE0 + src_sampler);

    // Progressively downsample through the mip chain
    for (size_t i = 0; i < mip_chain.size(); i++) {
        const BloomMip &mip = mip_chain[i];
        RenderScopeDescriptor descriptor;
        descriptor.extent = {static_cast<u32>(mip.int_size.x()), static_cast<u32>(mip.int_size.y())};
        RenderColorAttachment color;
        color.texture = mip.texture;
        color.load_operation = AttachmentLoadOperation::Clear;
        descriptor.colors.push_back(std::move(color));
        auto scope = RenderTargetScope::begin(backend::Runtime::immediate(), std::move(descriptor));
        if (!scope) {
            VERNON_PANIC("Failed to begin bloom downsample: {}", scope.unwrap_err());
        }
        // Render screen-filled quad of resolution of current mip
        RenderPass::renderQuad();

        // Set current mip resolution as srcResolution for next iteration
        downsample_shader.SetUniformLocation(mip.size.data(), UniformType::Vector2, 1, "srcResolution");
        // Set current mip as texture input for next iteration
        mip.texture.bindTexture(GL_TEXTURE0 + src_sampler);
        // Disable Karis average for consequent downsamples
        if (i == 0) {
            int level = 1;
            downsample_shader.SetUniformLocation(&level, UniformType::Int, 1, "mipLevel");
        }
        auto finished = scope.unwrap().finish();
        if (!finished) {
            VERNON_PANIC("Failed to finish bloom downsample: {}", finished.unwrap_err());
        }
    }
    downsample_shader.shaderRelease();
}

void BloomPass::renderUpsamples(float filter_radius) {
    upsample_shader.shaderBind();
    upsample_shader.SetUniformLocation(&filter_radius, UniformType::Float, 1, "filterRadius");

    // Enable additive blending
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE);
    glBlendEquation(GL_FUNC_ADD);

    int sampler = upsample_shader.allocateSamplerID();
    upsample_shader.SetUniformLocation(&sampler, UniformType::Sampler2D, 1, "srcTexture");
    for (int i = (int)mip_chain.size() - 1; i > 0; --i) {
        const BloomMip &mip = mip_chain[i];
        const BloomMip &next_mip = mip_chain[i - 1];

        // Bind viewport and texture from where to read
        mip.texture.bindTexture(GL_TEXTURE0 + sampler);

        // Set framebuffer render target (we write to this texture)
        RenderScopeDescriptor descriptor;
        descriptor.extent = {static_cast<u32>(next_mip.int_size.x()), static_cast<u32>(next_mip.int_size.y())};
        RenderColorAttachment color;
        color.texture = next_mip.texture;
        color.load_operation = AttachmentLoadOperation::Clear;
        descriptor.colors.push_back(std::move(color));
        auto scope = RenderTargetScope::begin(backend::Runtime::immediate(), std::move(descriptor));
        if (!scope) {
            VERNON_PANIC("Failed to begin bloom upsample: {}", scope.unwrap_err());
        }
        // Render screen-filled quad of resolution of current mip
        RenderPass::renderQuad();

        auto finished = scope.unwrap().finish();
        if (!finished) {
            VERNON_PANIC("Failed to finish bloom upsample: {}", finished.unwrap_err());
        }
    }

    // Disable additive blending
    // glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    // glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDisable(GL_BLEND);
    upsample_shader.shaderRelease();
}

void BloomPass::renderBloomTexture(const Texture2D &src_texture, float filter_radius) {
    renderDownsamples(src_texture);
    renderUpsamples(filter_radius);
}

void BloomPass::render() {
    Scene *scene = context->scene;
    const RenderTarget &target = scene->renderTarget();
    renderBloomTexture(target.color(1), bloom_filter_radius);
    auto scope = RenderTargetScope::begin(backend::Runtime::immediate(), renderScopeDescriptor(target));
    if (!scope) {
        VERNON_PANIC("Failed to begin bloom composite: {}", scope.unwrap_err());
    }

    // glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    bloom_shader.shaderBind();

    int color_sampler = bloom_shader.allocateSamplerID();
    bloom_shader.SetUniformLocation(&color_sampler, UniformType::Sampler2D, 1, "scene");
    target.color(0).bindTexture(GL_TEXTURE0 + color_sampler);

    int bloom_sampler = bloom_shader.allocateSamplerID();
    bloom_shader.SetUniformLocation(&bloom_sampler, UniformType::Sampler2D, 1, "bloomBlur");
    bloomTexture().bindTexture(GL_TEXTURE0 + bloom_sampler);

    bloom_shader.SetUniformLocation(&exposure, UniformType::Float, 1, "exposure");
    RenderPass::renderQuad();

    bloom_shader.shaderRelease();
    auto finished = scope.unwrap().finish();
    if (!finished) {
        VERNON_PANIC("Failed to finish bloom composite: {}", finished.unwrap_err());
    }
}

const Texture2D &BloomPass::bloomMipTexture(int index) const {
    int size = (int)mip_chain.size();
    return mip_chain[(index > size - 1) ? size - 1 : (index < 0) ? 0 : index].texture;
}

} // namespace render
} // namespace vernon

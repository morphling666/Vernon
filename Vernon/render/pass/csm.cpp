#include "csm.h"
#include "asset/asset_service.h"
#include "backends/OpenGL/opengl_impl.h"
#include "backends/runtime.h"
#include "env.h"
#include "logger/logger.h"
#include "scene/scene.h"

namespace vernon {
namespace render {

CascadedShadowMapPass::CascadedShadowMapPass(RenderContext *ctx, const std::shared_ptr<SurfaceMeshRenderer> &renderer,
                                             const std::shared_ptr<DirectionalLight> &light, int width, int height,
                                             int slice)
    : RenderPass("CSM Pass"), resolution_width(width), resolution_height(height), cascaded_slice(slice),
      _target(defaultResidentStorage(), width, height), shadow_texture(cascaded_slice), cascaded_z_far(cascaded_slice),
      light_VP(cascaded_slice), context(ctx) {

    sun_light = light;
    renderer_ = renderer;
    shader = *asset::AssetService::load<Shader>("ShadowMap").unwrap();

    Texture2DDescriptor descriptor;
    descriptor.size = {static_cast<u32>(width), static_cast<u32>(height)};
    descriptor.format = TextureFormat::D32Float;
    descriptor.usage = TextureUsage::Sampled | TextureUsage::DepthStencilAttachment | TextureUsage::TransferSource;
    SamplerDescriptor2D sampler;
    sampler.address_modes = {SamplerAddressMode::ClampToEdge, SamplerAddressMode::ClampToEdge};
    sampler.min_filter = SamplerFilter::Nearest;
    sampler.mag_filter = SamplerFilter::Nearest;
    for (int i = 0; i < cascaded_slice; ++i) {
        if (i == 0) {
            auto attached = _target.attachDepth(descriptor, sampler);
            if (!attached) {
                VERNON_PANIC("Failed to create cascaded shadow target: {}", attached.unwrap_err());
            }
        } else {
            shadow_texture[i].createTexture(descriptor, sampler);
        }
    }
    shadow_texture[0] = _target.depth();
}

const Texture2D &CascadedShadowMapPass::getShadowTexture(int slice_id) const { return shadow_texture[slice_id]; }

void CascadedShadowMapPass::updateLightVP() {
    Scene *scene = context->scene;
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    float dist = camera->zFar() - camera->zNear();
    float avg_dist = dist / cascaded_slice;
    cascaded_z_far[cascaded_slice - 1] = camera->zFar();
    geometry::AxisAlignedBound3f aabb = scene->getBoundBox();
    for (int i = 0; i < cascaded_slice; ++i) {
        cascaded_z_far[i] = camera->zNear() + avg_dist * (i + 1);
        ViewField field = camera->getViewFieldBetweenZ(cascaded_z_far[i] - avg_dist, cascaded_z_far[i]);
        light_VP[i] = sun_light->calcLightVPMatrix(aabb, resolution_width, resolution_height);
    }
}

void CascadedShadowMapPass::render() {
    updateLightVP();
    for (int i = 0; i < cascaded_slice; ++i) {
        RenderScopeDescriptor descriptor;
        descriptor.extent = {static_cast<u32>(resolution_width), static_cast<u32>(resolution_height)};
        RenderDepthStencilAttachment depth;
        depth.texture = shadow_texture[i];
        depth.depth_load_operation = AttachmentLoadOperation::Clear;
        descriptor.depth_stencil = std::move(depth);
        auto scope = RenderTargetScope::begin(backend::Runtime::immediate(), std::move(descriptor));
        if (!scope) {
            VERNON_PANIC("Failed to begin cascaded shadow pass: {}", scope.unwrap_err());
        }
        shader.shaderBind();
        Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
        shader.SetUniformLocation(light_VP[i].data(), UniformType::Matrix4, 1, "lightMVP");
        shader.SetUniformLocation(model.data(), UniformType::Matrix4, 1, "model");

        shader.shaderRelease();
        auto finished = scope.unwrap().finish();
        if (!finished) {
            VERNON_PANIC("Failed to finish cascaded shadow pass: {}", finished.unwrap_err());
        }
    }
}

// --- ShadowMapPass ---

ShadowMapPass::ShadowMapPass(RenderContext *ctx, DirectionalLight *light, MeshPreProcessor *preprocessor, i32 width,
                             i32 height, i32 slice)
    : RenderPass("CSM Pass"), resolution_width_(width), resolution_height_(height), cascaded_slice_(slice),
      target_(defaultResidentStorage(), width, height), shadow_texture_(cascaded_slice_),
      cascaded_z_far_(cascaded_slice_), light_VP_(cascaded_slice_), context_(ctx), sun_light_(light),
      preprocessor_(preprocessor) {

    shader_ = *asset::AssetService::load<Shader>("ShadowMap").unwrap();

    Texture2DDescriptor descriptor;
    descriptor.size = {static_cast<u32>(width), static_cast<u32>(height)};
    descriptor.format = TextureFormat::D32Float;
    descriptor.usage = TextureUsage::Sampled | TextureUsage::DepthStencilAttachment | TextureUsage::TransferSource;
    SamplerDescriptor2D sampler;
    sampler.address_modes = {SamplerAddressMode::ClampToEdge, SamplerAddressMode::ClampToEdge};
    sampler.min_filter = SamplerFilter::Nearest;
    sampler.mag_filter = SamplerFilter::Nearest;
    for (int i = 0; i < cascaded_slice_; ++i) {
        if (i == 0) {
            auto attached = target_.attachDepth(descriptor, sampler);
            if (!attached) {
                VERNON_PANIC("Failed to create shadow target: {}", attached.unwrap_err());
            }
        } else {
            shadow_texture_[i].createTexture(descriptor, sampler);
        }
    }
    shadow_texture_[0] = target_.depth();

    addPort(utils::Port("light mvp", &light_VP_, this), outputs());
    addPort(utils::Port("shadow map", &shadow_texture_, this), outputs());
}

const Texture2D &ShadowMapPass::getShadowTexture(int slice_id) const { return shadow_texture_[slice_id]; }

void ShadowMapPass::updateLightVP() {
    Scene *scene = context_->scene;
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    f32 dist = camera->zFar() - camera->zNear();
    f32 avg_dist = dist / cascaded_slice_;
    cascaded_z_far_[cascaded_slice_ - 1] = camera->zFar();
    geometry::AxisAlignedBound3f aabb = scene->getBoundBox();
    for (int i = 0; i < cascaded_slice_; ++i) {
        cascaded_z_far_[i] = camera->zNear() + avg_dist * (i + 1);
        ViewField field = camera->getViewFieldBetweenZ(cascaded_z_far_[i] - avg_dist, cascaded_z_far_[i]);
        light_VP_[i] = sun_light_->calcLightVPMatrix(aabb, resolution_width_, resolution_height_);
    }
}

void ShadowMapPass::renderShadowBatch(const DrawBatch &batch) {
    if (!batch.emitter || batch.emitter->empty() || !batch.instance_bos)
        return;

    std::vector<ShaderInput> inputs(2);
    inputs[0] = ShaderInput{VertexAttrTag(VertexAttrTag::Position), 0, 1};
    for (u32 id = 0; id < batch.instance_bos->size(); ++id) {
        inputs[1] = ShaderInput{VertexAttrTag(VertexAttrTag::Transform, id), 1, 4};
        batch.emitter->bindVertexAttrs(shader_.getProgramID(), inputs);
        batch.emitter->drawCall(batch.draw_mode, batch.instance_count);
    }
}

void ShadowMapPass::render() {
    updateLightVP();
    for (int i = 0; i < cascaded_slice_; ++i) {
        RenderScopeDescriptor descriptor;
        descriptor.extent = {static_cast<u32>(resolution_width_), static_cast<u32>(resolution_height_)};
        RenderDepthStencilAttachment depth;
        depth.texture = shadow_texture_[i];
        depth.depth_load_operation = AttachmentLoadOperation::Clear;
        descriptor.depth_stencil = std::move(depth);
        auto scope = RenderTargetScope::begin(backend::Runtime::immediate(), std::move(descriptor));
        if (!scope) {
            VERNON_PANIC("Failed to begin shadow pass: {}", scope.unwrap_err());
        }
        shader_.shaderBind();
        shader_.SetUniformLocation(light_VP_[i].data(), UniformType::Matrix4, 1, "lightMVP");

        for (const auto &batch : preprocessor_->opaqueDrawList()) {
            renderShadowBatch(batch);
        }

        shader_.shaderRelease();
        auto finished = scope.unwrap().finish();
        if (!finished) {
            VERNON_PANIC("Failed to finish shadow pass: {}", finished.unwrap_err());
        }
    }
}

} // namespace render
} // namespace vernon

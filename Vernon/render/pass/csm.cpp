#include "csm.h"
#include "env.h"
#include "logger/logger.h"
#include "scene/assets.h"
#include "scene/scene.h"

namespace vernon {
namespace render {

CascadedShadowMapPass::CascadedShadowMapPass(RenderContext *ctx, const std::shared_ptr<SurfaceMeshRenderer> &renderer,
                                             const std::shared_ptr<DirectionalLight> &light, int width, int height,
                                             int slice)
    : RenderPass("CSM Pass"), resolution_width(width), resolution_height(height), cascaded_slice(slice),
      _framebuffer(width, height), shadow_texture(cascaded_slice), cascaded_z_far(cascaded_slice),
      light_VP(cascaded_slice), context(ctx) {

    sun_light = light;
    renderer_ = renderer;
    shader = assets_manager.getShaderByName("ShadowMap");

    GLTexImage2D tex_image;
    tex_image.size = {width, height};
    tex_image.internalformat = GL_DEPTH_COMPONENT32F;
    tex_image.format = GL_DEPTH_COMPONENT;
    tex_image.type = GL_FLOAT;

    std::vector<GLTextureParameter> params = {{GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE},
                                              {GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE},
                                              {GL_TEXTURE_MIN_FILTER, GL_NEAREST},
                                              {GL_TEXTURE_MAG_FILTER, GL_NEAREST}};
    for (int i = 0; i < cascaded_slice; ++i) {
        if (i == 0) {
            _framebuffer.attachTexture(tex_image, params, GL_DEPTH_ATTACHMENT);
        } else {
            shadow_texture[i].createTexture(tex_image, params);
        }
    }
    _framebuffer.build();
    shadow_texture[0] = _framebuffer.texture(GL_DEPTH_ATTACHMENT);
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
    VernonOpenGLBackend.glViewport(0, 0, _framebuffer.width(), _framebuffer.height());
    for (int i = 0; i < cascaded_slice; ++i) {
        _framebuffer.bind();
        VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        shader.shaderBind();
        Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
        shader.SetUniformLocation(light_VP[i].data(), UniformType::Matrix4, 1, "lightMVP");
        shader.SetUniformLocation(model.data(), UniformType::Matrix4, 1, "model");

        shader.shaderRelease();
        _framebuffer.unbind();
    }
}

// --- ShadowMapPass ---

ShadowMapPass::ShadowMapPass(RenderContext *ctx, DirectionalLight *light, MeshPreProcessor *preprocessor, i32 width,
                             i32 height, i32 slice)
    : RenderPass("CSM Pass"), resolution_width_(width), resolution_height_(height), cascaded_slice_(slice),
      framebuffer_(width, height), shadow_texture_(cascaded_slice_), cascaded_z_far_(cascaded_slice_),
      light_VP_(cascaded_slice_), context_(ctx), sun_light_(light), preprocessor_(preprocessor) {

    shader_ = assets_manager.getShaderByName("ShadowMap");

    GLTexImage2D tex_image;
    tex_image.size = {width, height};
    tex_image.internalformat = GL_DEPTH_COMPONENT32F;
    tex_image.format = GL_DEPTH_COMPONENT;
    tex_image.type = GL_FLOAT;

    std::vector<GLTextureParameter> params = {{GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE},
                                              {GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE},
                                              {GL_TEXTURE_MIN_FILTER, GL_NEAREST},
                                              {GL_TEXTURE_MAG_FILTER, GL_NEAREST}};
    for (int i = 0; i < cascaded_slice_; ++i) {
        if (i == 0) {
            framebuffer_.attachTexture(tex_image, params, GL_DEPTH_ATTACHMENT);
        } else {
            shadow_texture_[i].createTexture(tex_image, params);
        }
    }
    framebuffer_.build();
    shadow_texture_[0] = framebuffer_.texture(GL_DEPTH_ATTACHMENT);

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
    VernonOpenGLBackend.glViewport(0, 0, framebuffer_.width(), framebuffer_.height());
    for (int i = 0; i < cascaded_slice_; ++i) {
        framebuffer_.bind();
        VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        shader_.shaderBind();
        shader_.SetUniformLocation(light_VP_[i].data(), UniformType::Matrix4, 1, "lightMVP");

        for (const auto &batch : preprocessor_->opaqueDrawList()) {
            renderShadowBatch(batch);
        }

        shader_.shaderRelease();
        framebuffer_.unbind();
    }
}

} // namespace render
} // namespace vernon

#include "csm.h"
#include "env.h"
#include "logger/logger.h"
#include "scene/assets.h"
#include "scene/scene.h"

namespace vernon {
namespace render {

CascadedShadowMapPass::CascadedShadowMapPass(RenderContext *ctx, const std::shared_ptr<SurfaceMeshPass> &pass,
                                             const std::shared_ptr<DirectionalLight> &light, int width, int height,
                                             int slice)
    : RenderPass("CSM Pass"), resolution_width(width), resolution_height(height), cascaded_slice(slice),
      _framebuffer(width, height), shadow_texture(cascaded_slice), cascaded_z_far(cascaded_slice),
      light_VP(cascaded_slice), context(ctx) {

    sun_light = light;
    mesh_pass = pass;
    // get shader from library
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
    // GLTexImage2D tex_image;
    // tex_image.size = {width, height};
    // tex_image.internalformat = GL_RGBA32F;
    // tex_image.format = GL_RGBA;
    // tex_image.type = GL_FLOAT;
    // _framebuffer.attachTexture(tex_image, GL_COLOR_ATTACHMENT0)
    //     .attachRenderBuffer(GL_DEPTH_COMPONENT, GL_DEPTH_ATTACHMENT)
    //     .build();
    // shadow_texture[0] = _framebuffer.texture(GL_COLOR_ATTACHMENT0);
}

const Texture2D &CascadedShadowMapPass::getShadowTexture(int slice_id) const {
    // utils::println("shadow map id={}", shadow_texture[slice_id].textureId());
    return shadow_texture[slice_id];
}

void CascadedShadowMapPass::updateLightVP() {
    Scene *scene = context->scene;
    // _framebuffer.resize(scene->width(), scene->height());
    // shadow_texture[0] = _framebuffer.texture(GL_DEPTH_ATTACHMENT);
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    float dist = camera->zFar() - camera->zNear();
    float avg_dist = dist / cascaded_slice;
    cascaded_z_far[cascaded_slice - 1] = camera->zFar();
    geometry::AxisAlignedBound3f aabb = scene->getBoundBox();
    for (int i = 0; i < cascaded_slice; ++i) {
        cascaded_z_far[i] = camera->zNear() + avg_dist * (i + 1);
        ViewField field = camera->getViewFieldBetweenZ(cascaded_z_far[i] - avg_dist, cascaded_z_far[i]);
        // light_VP[i] = sun_light->calcLightVPMatrix(field, resolution_width, resolution_height);
        // light_VP[i] = sun_light->calcLightVPMatrix(aabb, scene->width(), scene->height());
        light_VP[i] = sun_light->calcLightVPMatrix(aabb, resolution_width, resolution_height);
    }

    // mesh_pass->setShadowMap(shadow_texture);
    // mesh_pass->setLightVP(light_VP);
}

void CascadedShadowMapPass::render() {
    updateLightVP();
    VernonOpenGLBackend.glViewport(0, 0, _framebuffer.width(), _framebuffer.height());
    for (int i = 0; i < cascaded_slice; ++i) {
        // _framebuffer.bindWithTexture(shadow_texture[i], GL_DEPTH_ATTACHMENT);
        _framebuffer.bind();
        VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        shader.shaderBind();
        Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
        shader.SetUniformLocation(light_VP[i].data(), MATRIX4x4, 1, "lightMVP");
        shader.SetUniformLocation(model.data(), MATRIX4x4, 1, "model");
        // mesh_pass->renderShadowMap();

        shader.shaderRelease();
        // restore framebuffer
        _framebuffer.unbind();
    }
}

ShadowMapPass::ShadowMapPass(RenderContext *ctx, DirectionalLight *light, SurfaceMeshPass *manager, int width,
                             int height, int slice)
    : RenderPass("CSM Pass"), resolution_width(width), resolution_height(height), cascaded_slice(slice),
      _framebuffer(width, height), shadow_texture(cascaded_slice), cascaded_z_far(cascaded_slice),
      light_VP(cascaded_slice), context(ctx), mesh_manager(manager) {

    sun_light = light;
    // get shader from library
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

    // expose outports
    addPort(utils::Port("light mvp", &light_VP, this), outputs());
    addPort(utils::Port("shadow map", &shadow_texture, this), outputs());
}

const Texture2D &ShadowMapPass::getShadowTexture(int slice_id) const {
    // utils::println("shadow map id={}", shadow_texture[slice_id].textureId());
    return shadow_texture[slice_id];
}

void ShadowMapPass::updateLightVP() {
    Scene *scene = context->scene;
    // _framebuffer.resize(scene->width(), scene->height());
    // shadow_texture[0] = _framebuffer.texture(GL_DEPTH_ATTACHMENT);
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    float dist = camera->zFar() - camera->zNear();
    float avg_dist = dist / cascaded_slice;
    cascaded_z_far[cascaded_slice - 1] = camera->zFar();
    geometry::AxisAlignedBound3f aabb = scene->getBoundBox();
    for (int i = 0; i < cascaded_slice; ++i) {
        cascaded_z_far[i] = camera->zNear() + avg_dist * (i + 1);
        ViewField field = camera->getViewFieldBetweenZ(cascaded_z_far[i] - avg_dist, cascaded_z_far[i]);
        // light_VP[i] = sun_light->calcLightVPMatrix(field, resolution_width, resolution_height);
        // light_VP[i] = sun_light->calcLightVPMatrix(aabb, scene->width(), scene->height());
        light_VP[i] = sun_light->calcLightVPMatrix(aabb, resolution_width, resolution_height);
    }
}

void ShadowMapPass::renderShadowMap(MaterialRenderGroup &group) {
    // only need vertex position attr in position 0
    std::unordered_map<VertexAttrTag, int> tag_to_loc;
    tag_to_loc[VertexAttrTag{VertexAttrTag::Position}] = 0;

    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    shader.SetUniformLocation(model.data(), MATRIX4x4, 1, "model");

    if (!group.nondeformable_emitter.empty()) {
        group.nondeformable_emitter.bindVertexAttrs(tag_to_loc);
        group.nondeformable_emitter.drawCall(DrawMode::Triangles);
        group.nondeformable_emitter.unbindVertexAttrs();
    }
    // dynamic group need different model matrix which have multiple draw calls
    for (auto &dyn_group : group.deformable_emitter) {
        Eigen::Matrix4f model_mat = dyn_group.first->model();
        shader.SetUniformLocation(model_mat.data(), MATRIX4x4, 1, "model");
        for (auto &emitter : dyn_group.second) {
            emitter.second.bindVertexAttrs(tag_to_loc);
            emitter.second.drawCall(DrawMode::Triangles);
            emitter.second.unbindVertexAttrs();
        }
    }
}

void ShadowMapPass::render() {
    updateLightVP();
    VernonOpenGLBackend.glViewport(0, 0, _framebuffer.width(), _framebuffer.height());
    for (int i = 0; i < cascaded_slice; ++i) {
        // _framebuffer.bindWithTexture(shadow_texture[i], GL_DEPTH_ATTACHMENT);
        _framebuffer.bind();
        VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        shader.shaderBind();
        shader.SetUniformLocation(light_VP[i].data(), MATRIX4x4, 1, "lightMVP");
        // draw faces which only produce depth
        for (auto &group : mesh_manager->opaqueGroups()) {
            renderShadowMap(group.second);
        }
        for (auto &group : mesh_manager->transparentGroups()) {
            renderShadowMap(group.second);
        }

        shader.shaderRelease();
        // restore framebuffer
        _framebuffer.unbind();
    }
}

} // namespace render
} // namespace vernon
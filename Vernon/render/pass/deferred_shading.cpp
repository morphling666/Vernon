#include "deferred_shading.h"
#include "logger/logger.h"
#include "scene/scene.h"

namespace vernon {
namespace render {

GeometryPass::GeometryPass(RenderContext *ctx, const std::shared_ptr<CascadedShadowMapPass> &shadow_pass,
                           const std::shared_ptr<SurfaceMeshInstanceRenderer> &renderer)
    : RenderPass("Geometry Pass"), shadow_pass(shadow_pass), renderer_(renderer), context(ctx) {
    std::string vert = vernon_base_dir + "shaders/deferred_shading/gbuffer.vert";
    std::string frag = vernon_base_dir + "shaders/deferred_shading/gbuffer.frag";
    shader.shaderInit(vert, frag);
    GLTexImage2D tex_image;
    tex_image.internalformat = GL_RGBA16F;
    tex_image.format = GL_RGBA;
    tex_image.type = GL_FLOAT;
    tex_image.size = {gbuffer.width(), gbuffer.height()};
    // albedo + normal + shadow + position + depth
    gbuffer.attachTexture(tex_image, GL_COLOR_ATTACHMENT0)
        .attachTexture(tex_image, GL_COLOR_ATTACHMENT1)
        .attachTexture(tex_image, GL_COLOR_ATTACHMENT2)
        .attachTexture(tex_image, GL_COLOR_ATTACHMENT3);

    GLTexImage2D depth_tex_image;
    depth_tex_image.size = {gbuffer.width(), gbuffer.height()};
    depth_tex_image.internalformat = GL_DEPTH_COMPONENT32F;
    depth_tex_image.format = GL_DEPTH_COMPONENT;
    depth_tex_image.type = GL_FLOAT;

    std::vector<GLTextureParameter> params = {{GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE},
                                              {GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE},
                                              {GL_TEXTURE_MIN_FILTER, GL_NEAREST},
                                              {GL_TEXTURE_MAG_FILTER, GL_NEAREST}};

    gbuffer.attachTexture(depth_tex_image, params, GL_DEPTH_ATTACHMENT).build();
}

const Texture2D &GeometryPass::positionTexture() const { return gbuffer.texture(GL_COLOR_ATTACHMENT3); }

const Texture2D &GeometryPass::normalTexture() const { return gbuffer.texture(GL_COLOR_ATTACHMENT1); }

const Texture2D &GeometryPass::visibilityTexture() const { return gbuffer.texture(GL_COLOR_ATTACHMENT2); }

const Texture2D &GeometryPass::depthTexture() const { return gbuffer.texture(GL_DEPTH_ATTACHMENT); }

const Texture2D &GeometryPass::albedoTexture() const { return gbuffer.texture(GL_COLOR_ATTACHMENT0); }

void GeometryPass::resize(int width, int height) { gbuffer.resize(width, height); }

void GeometryPass::render() {
    Scene *scene = context->scene;
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    VernonOpenGLBackend.glViewport(0, 0, gbuffer.width(), gbuffer.height());
    gbuffer.bind();
    VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    shader.shaderBind();
    // camera setup
    shader.SetUniformLocation(camera->projection().data(), MATRIX4x4, 1, "projection");
    shader.SetUniformLocation(camera->view().data(), MATRIX4x4, 1, "view");
    shader.SetUniformLocation(model.data(), MATRIX4x4, 1, "model");
    // setup shadow map
    int shadow_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&shadow_sampler, SAMPLER2D, 1, "ShadowMap");
    shadow_pass->getShadowTexture(0).bindTexture(GL_TEXTURE0 + shadow_sampler);
    auto light = shadow_pass->light();
    LightType light_type = light->type();
    shader.SetUniformLocation(&light_type, SCALAR_INT, 1, "light.type");
    shader.SetUniformLocation(light->direction().data(), VECTOR3, 1, "light.direction");
    shader.SetUniformLocation(light->radiance().data(), VECTOR3, 1, "light.radiance");
    shader.SetUniformLocation(shadow_pass->lightVP(0).data(), MATRIX4x4, 1, "lightMVP");

    int albedo_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&albedo_sampler, SAMPLER2D, 1, "Kd");

    int normal_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&normal_sampler, SAMPLER2D, 1, "Nt");
    for (auto &group : renderer_->opaqueGroups()) {
        // setup material related texture
        auto *material = group.second.getMateral();
        material->diffuseTexture.bindTexture(GL_TEXTURE0 + albedo_sampler);

        material->normalTexture.bindTexture(GL_TEXTURE0 + normal_sampler);
        // prepare VAO, VBO, EBO
        // group.second.prepareRuntimeResource();
        // // draw
        // VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, group.second.triangle_index_buffer.size(), GL_UNSIGNED_INT,
        // 0);
        // // delete VAO, VBO, EBO
        // group.second.releaseRuntimeResource();

        shader.shaderRelease();
    }
    // restore framebuffer
    gbuffer.unbind();
}

LightingPass::LightingPass(RenderContext *ctx, const std::shared_ptr<GeometryPass> &gpass,
                           const FrameBuffer &shading_framebuffer)
    : RenderPass("Light Pass"), geometry_pass(gpass), shading_framebuffer(shading_framebuffer), context(ctx) {
    shader.shaderInit(vernon_base_dir + "shaders/deferred_shading/shading.vert",
                      vernon_base_dir + "shaders/deferred_shading/shading.frag");
    stencil_shader.shaderInit(vernon_base_dir + "shaders/deferred_shading/light_attenua.vert",
                              vernon_base_dir + "shaders/deferred_shading/light_attenua.frag");
    dir_light_shader.shaderInit(vernon_base_dir + "shaders/deferred_shading/direction_light.vert",
                                vernon_base_dir + "shaders/deferred_shading/direction_light.frag");
}

void LightingPass::update() {
    Scene *scene = context->scene;
    auto lights = scene->getLights();
    for (auto &light : lights) {
        if (auto sl = std::dynamic_pointer_cast<SpotLight>(light)) {
            derferred_lights.emplace_back(light);
        } else if (auto pl = std::dynamic_pointer_cast<PointLight>(light)) {
            derferred_lights.emplace_back(light);
        } else if (auto dl = std::dynamic_pointer_cast<DirectionalLight>(light)) {
            dir_lights.emplace_back(dl);
        }
    }
    int size = derferred_lights.size();
    // light_render_group.resize(size);
    for (int i = 0; i < size; ++i) {
        if (auto sl = std::dynamic_pointer_cast<SpotLight>(derferred_lights[i])) {
            geometry::PolygonMesh *mesh = sl->attenuationGeometry();
            // light_render_group[i].addGroup(mesh, mesh->getMaterialGroup().begin()->second);
        } else if (auto pl = std::dynamic_pointer_cast<PointLight>(derferred_lights[i])) {
            geometry::PolygonMesh *mesh = pl->attenuationGeometry();
            // light_render_group[i].addGroup(mesh, mesh->getMaterialGroup().begin()->second);
        }
    }
}

void LightingPass::derferredLightShading(int light_index) {
    // shading pass
    Scene *scene = context->scene;
    std::shared_ptr<Camera> camera = scene->getActiveCamera();

    shader.shaderBind();
    shader.SetUniformLocation(camera->projection().data(), MATRIX4x4, 1, "projection");
    shader.SetUniformLocation(camera->view().data(), MATRIX4x4, 1, "view");
    shader.SetUniformLocation(camera->position().data(), MATRIX4x4, 1, "cameraPos");
    // light setup
    LightType light_type = derferred_lights[light_index]->type();
    shader.SetUniformLocation(&light_type, SCALAR_INT, 1, "light.type");
    if (auto sl = std::dynamic_pointer_cast<SpotLight>(derferred_lights[light_index])) {
        shader.SetUniformLocation(sl->position().data(), VECTOR3, 1, "light.position");
        shader.SetUniformLocation(sl->direction().data(), VECTOR3, 1, "light.direction");
        shader.SetUniformLocation(sl->intensity().data(), VECTOR3, 1, "light.intensity");
        shader.SetUniformLocation(&sl->inner(), SCALAR_FLOAT, 1, "light.cutoff");
        shader.SetUniformLocation(&sl->outer(), SCALAR_FLOAT, 1, "light.outer_cutoff");
        shader.SetUniformLocation(&sl->attenuation().constant, SCALAR_FLOAT, 1, "light.constant");
        shader.SetUniformLocation(&sl->attenuation().linear, SCALAR_FLOAT, 1, "light.linear");
        shader.SetUniformLocation(&sl->attenuation().quadratic, SCALAR_FLOAT, 1, "light.quadratic");
    } else if (auto pl = std::dynamic_pointer_cast<PointLight>(derferred_lights[light_index])) {
        shader.SetUniformLocation(pl->position().data(), VECTOR3, 1, "light.position");
        shader.SetUniformLocation(pl->intensity().data(), VECTOR3, 1, "light.intensity");
        shader.SetUniformLocation(&pl->attenuation().constant, SCALAR_FLOAT, 1, "light.constant");
        shader.SetUniformLocation(&pl->attenuation().linear, SCALAR_FLOAT, 1, "light.linear");
        shader.SetUniformLocation(&pl->attenuation().quadratic, SCALAR_FLOAT, 1, "light.quadratic");
    }
    int albedo_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&albedo_sampler, SAMPLER2D, 1, "albedoMap");
    geometry_pass->albedoTexture().bindTexture(GL_TEXTURE0 + albedo_sampler);

    int pos_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&pos_sampler, SAMPLER2D, 1, "positionMap");
    geometry_pass->positionTexture().bindTexture(GL_TEXTURE0 + pos_sampler);

    int normal_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&normal_sampler, SAMPLER2D, 1, "normalMap");
    geometry_pass->normalTexture().bindTexture(GL_TEXTURE0 + normal_sampler);

    int shadow_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&shadow_sampler, SAMPLER2D, 1, "shadowMap");
    geometry_pass->visibilityTexture().bindTexture(GL_TEXTURE0 + shadow_sampler);

    // glStencilFunc(GL_NOTEQUAL, 0, 0xFF);
    glStencilFunc(GL_EQUAL, 0, 0xFF);

    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendEquation(GL_FUNC_ADD);
    glBlendFunc(GL_ONE, GL_ONE);

    glEnable(GL_CULL_FACE);
    // if we don't cull front face, when camera in light attenua, we can't see anything
    glCullFace(GL_FRONT);

    // light_render_group[light_index].prepareRuntimeResource();
    // VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, light_render_group[light_index].triangle_index_buffer.size(),
    //                                    GL_UNSIGNED_INT, 0);
    // light_render_group[light_index].releaseRuntimeResource();

    glCullFace(GL_BACK);

    glDisable(GL_BLEND);
    shader.shaderRelease();
}

void LightingPass::directionalLightShading(const std::shared_ptr<DirectionalLight> &light) {
    Scene *scene = context->scene;
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE);
    dir_light_shader.shaderBind();
    dir_light_shader.SetUniformLocation(camera->projection().data(), MATRIX4x4, 1, "projection");
    dir_light_shader.SetUniformLocation(camera->view().data(), MATRIX4x4, 1, "view");
    dir_light_shader.SetUniformLocation(camera->position().data(), MATRIX4x4, 1, "cameraPos");

    LightType light_type = light->type();
    dir_light_shader.SetUniformLocation(&light_type, SCALAR_INT, 1, "light.type");
    dir_light_shader.SetUniformLocation(light->direction().data(), VECTOR3, 1, "light.direction");
    dir_light_shader.SetUniformLocation(light->radiance().data(), VECTOR3, 1, "light.radiance");

    int albedo_sampler = dir_light_shader.allocateSamplerID();
    dir_light_shader.SetUniformLocation(&albedo_sampler, SAMPLER2D, 1, "albedoMap");
    geometry_pass->albedoTexture().bindTexture(GL_TEXTURE0 + albedo_sampler);

    int pos_sampler = dir_light_shader.allocateSamplerID();
    dir_light_shader.SetUniformLocation(&pos_sampler, SAMPLER2D, 1, "positionMap");
    geometry_pass->positionTexture().bindTexture(GL_TEXTURE0 + pos_sampler);

    int normal_sampler = dir_light_shader.allocateSamplerID();
    dir_light_shader.SetUniformLocation(&normal_sampler, SAMPLER2D, 1, "normalMap");
    geometry_pass->normalTexture().bindTexture(GL_TEXTURE0 + normal_sampler);

    int shadow_sampler = dir_light_shader.allocateSamplerID();
    dir_light_shader.SetUniformLocation(&shadow_sampler, SAMPLER2D, 1, "shadowMap");
    geometry_pass->visibilityTexture().bindTexture(GL_TEXTURE0 + shadow_sampler);

    renderQuad();
    dir_light_shader.shaderRelease();
    glDisable(GL_BLEND);
}

void LightingPass::render() {
    Scene *scene = context->scene;
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    // copy depth from gbuffer to shading buffer
    const FrameBuffer &default_fb = scene->framebuffer();
    int width = default_fb.width();
    int height = default_fb.height();
    auto lights = scene->getLights();
    VernonOpenGLBackend.glViewport(0, 0, width, height);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, geometry_pass->gBuffer().framebufferId());
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, default_fb.framebufferId()); // write to default framebuffer
    glBlitFramebuffer(0, 0, width, height, 0, 0, width, height, GL_DEPTH_BUFFER_BIT, GL_NEAREST);

    // bind shading frame
    default_fb.bind();
    glClear(GL_COLOR_BUFFER_BIT);

    int size = derferred_lights.size();
    glDepthMask(GL_FALSE);
    glEnable(GL_STENCIL_TEST);

    for (int i = 0; i < size; ++i) {
        // stencil pass
        stencil_shader.shaderBind();
        stencil_shader.SetUniformLocation(camera->projection().data(), MATRIX4x4, 1, "projection");
        stencil_shader.SetUniformLocation(camera->view().data(), MATRIX4x4, 1, "view");

        glEnable(GL_DEPTH_TEST);
        glDisable(GL_CULL_FACE);

        glClear(GL_STENCIL_BUFFER_BIT);
        // We need the stencil test to be enabled but we want it
        // to succeed always. Only the depth test matters.
        glStencilFunc(GL_ALWAYS, 0, 0);
        // see https://ogldev.org/www/tutorial37/tutorial37.html for update stencil buffer
        glStencilOpSeparate(GL_BACK, GL_KEEP, GL_INCR_WRAP, GL_KEEP);
        glStencilOpSeparate(GL_FRONT, GL_KEEP, GL_DECR_WRAP, GL_KEEP);
        // light_render_group[i].prepareRuntimeResource();
        // VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, light_render_group[i].triangle_index_buffer.size(),
        //                                    GL_UNSIGNED_INT, 0);
        // light_render_group[i].releaseRuntimeResource();
        stencil_shader.shaderRelease();
        // spot/spot light shading pass
        derferredLightShading(i);
    }
    // directional shading pass
    for (auto &light : dir_lights) {
        directionalLightShading(light);
    }

    glDepthMask(GL_TRUE);
    glDisable(GL_STENCIL_TEST);
    default_fb.unbind();
}

} // namespace render
} // namespace vernon
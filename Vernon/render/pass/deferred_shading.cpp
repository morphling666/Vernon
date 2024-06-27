#include "deferred_shading.h"
#include "scene/scene.h"

namespace Vernon {
namespace Render {

GeometryPass::GeometryPass(RenderContext *ctx, const std::shared_ptr<CascadedShadowMapPass> &shadow_pass,
                           const std::shared_ptr<SurfaceMeshPass> &mesh_pass)
    : RenderPass("Geometry Pass"), shadow_pass(shadow_pass), mesh_pass(mesh_pass), context(ctx) {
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

void GeometryPass::update() {}

void GeometryPass::render(Scene *scene) {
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
    for (auto &group : mesh_pass->opaqueGroups()) {
        // setup material related texture
        auto material = group.second.material;
        material->diffuseTexture.bindTexture(GL_TEXTURE0 + albedo_sampler);

        material->normalTexture.bindTexture(GL_TEXTURE0 + normal_sampler);
        // prepare VAO, VBO, EBO
        group.second.prepareRuntimeResource();
        // draw
        VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, group.second.triangle_index_buffer.size(), GL_UNSIGNED_INT, 0);
        // delete VAO, VBO, EBO
        group.second.releaseRuntimeResource();

        shader.shaderRelease();
    }
    // restore framebuffer
    gbuffer.unbind();
}

LightingPass::LightingPass(RenderContext *ctx, const FrameBuffer &gbuffer, const FrameBuffer &shading_framebuffer)
    : RenderPass("Light Pass"), gbuffer(gbuffer), shading_framebuffer(shading_framebuffer), context(ctx) {
    shader.shaderInit(vernon_base_dir + "shaders/deferred_shaing/light_attenua.vert",
                      vernon_base_dir + "shaders/deferred_shaing/light_attenua.frag");
    stencil_shader.shaderInit(vernon_base_dir + "shaders/deferred_shaing/attenua.vert",
                              vernon_base_dir + "shaders/deferred_shaing/attenua.vert");
}

void LightingPass::update() {
    Scene *scene = context->getResource<Scene *>("Scene");
    auto lights = scene->getLights();
    for (auto &light : lights) {
        if (auto sl = std::dynamic_pointer_cast<SpotLight>(light)) {
            Geometry::PolygonMesh *mesh = sl->attenuationGeometry().get();
            light_render_group.addGroup(mesh, mesh->getMaterialGroup().begin()->second);
        } else if (auto pl = std::dynamic_pointer_cast<PointLight>(light)) {
            Geometry::PolygonMesh *mesh = sl->attenuationGeometry().get();
            light_render_group.addGroup(mesh, mesh->getMaterialGroup().begin()->second);
        } else if (auto dl = std::dynamic_pointer_cast<DirectionalLight>(light)) {
            dir_lights.emplace_back(dl);
        }
    }
}

void LightingPass::renderLightAttenuation() {
    light_render_group.prepareRuntimeResource();
    VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, light_render_group.triangle_index_buffer.size(), GL_UNSIGNED_INT,
                                       0);
    light_render_group.releaseRuntimeResource();
}

void LightingPass::render(Scene *scene) {
    // copy depth from gbuffer to shading buffer
    int width = shading_framebuffer.width();
    int height = shading_framebuffer.height();
    auto lights = scene->getLights();
    glBindFramebuffer(GL_READ_FRAMEBUFFER, gbuffer.framebufferId());
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, shading_framebuffer.framebufferId()); // write to default framebuffer
    glBlitFramebuffer(0, 0, width, height, 0, 0, width, height, GL_DEPTH_BUFFER_BIT, GL_NEAREST);

    VernonOpenGLBackend.glViewport(0, 0, width, height);
    // bind shading frame
    shading_framebuffer.bind();

    glDepthMask(GL_FALSE);
    glEnable(GL_STENCIL_TEST);
    glEnable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);

    glClear(GL_STENCIL_BUFFER_BIT);

    // We need the stencil test to be enabled but we want it
    // to succeed always. Only the depth test matters.
    glStencilFunc(GL_ALWAYS, 0, 0);

    glStencilOpSeparate(GL_BACK, GL_KEEP, GL_INCR_WRAP, GL_KEEP);
    glStencilOpSeparate(GL_FRONT, GL_KEEP, GL_DECR_WRAP, GL_KEEP);

    stencil_shader.shaderBind();
    // cull back face
    renderLightAttenuation();
    stencil_shader.shaderRelease();
    // cull front face
    shader.shaderBind();
    for (auto &light : lights) {
        glStencilFunc(GL_NOTEQUAL, 0, 0xFF);

        glDisable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendEquation(GL_FUNC_ADD);
        glBlendFunc(GL_ONE, GL_ONE);

        glEnable(GL_CULL_FACE);
        glCullFace(GL_FRONT);

        glCullFace(GL_BACK);

        glDisable(GL_BLEND);
    }
    renderLightAttenuation();

    glDisable(GL_STENCIL_TEST);

    shader.shaderRelease();
    // shading pass, cur frame + prev frame
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE);

    renderQuad();

    shading_framebuffer.unbind();
}

} // namespace Render
} // namespace Vernon
#include "deferred_shading.h"
#include "backends/OpenGL/opengl_impl.h"
#include "backends/runtime.h"
#include "logger/logger.h"
#include "render/render_target_scope.h"
#include "scene/scene.h"

namespace vernon {
namespace render {

GeometryPass::GeometryPass(RenderContext *ctx, const std::shared_ptr<CascadedShadowMapPass> &shadow_pass,
                           const std::shared_ptr<SurfaceMeshRenderer> &renderer)
    : RenderPass("Geometry Pass"), gbuffer(defaultResidentStorage()), shadow_pass(shadow_pass), renderer_(renderer),
      context(ctx) {
    std::string vert = vernon_base_dir + "Vernon/shaders/deferred_shading/gbuffer.vert";
    std::string frag = vernon_base_dir + "Vernon/shaders/deferred_shading/gbuffer.frag";
    shader.shaderInit(vert, frag);
    Texture2DDescriptor descriptor;
    descriptor.format = TextureFormat::RGBA16Float;
    descriptor.size = {static_cast<u32>(gbuffer.width()), static_cast<u32>(gbuffer.height())};
    // albedo + normal + shadow + position + depth
    for (u32 location = 0; location < 4; ++location) {
        auto attached = gbuffer.attachColor(location, descriptor);
        if (!attached) {
            VERNON_PANIC("Failed to create G-buffer color target: {}", attached.unwrap_err());
        }
    }

    Texture2DDescriptor depth_descriptor;
    depth_descriptor.size = descriptor.size;
    depth_descriptor.format = TextureFormat::D32FloatS8UInt;
    SamplerDescriptor2D depth_sampler;
    depth_sampler.address_modes = {SamplerAddressMode::ClampToEdge, SamplerAddressMode::ClampToEdge};
    depth_sampler.min_filter = SamplerFilter::Nearest;
    depth_sampler.mag_filter = SamplerFilter::Nearest;

    auto attached = gbuffer.attachDepth(depth_descriptor, depth_sampler);
    if (!attached) {
        VERNON_PANIC("Failed to create G-buffer depth target: {}", attached.unwrap_err());
    }
}

const Texture2D &GeometryPass::positionTexture() const { return gbuffer.color(3); }

const Texture2D &GeometryPass::normalTexture() const { return gbuffer.color(1); }

const Texture2D &GeometryPass::visibilityTexture() const { return gbuffer.color(2); }

const Texture2D &GeometryPass::depthTexture() const { return gbuffer.depth(); }

const Texture2D &GeometryPass::albedoTexture() const { return gbuffer.color(0); }

void GeometryPass::resize(int width, int height) {
    auto resized = gbuffer.resize(width, height);
    if (!resized) {
        VERNON_PANIC("Failed to resize G-buffer: {}", resized.unwrap_err());
    }
}

void GeometryPass::render() {
    Scene *scene = context->scene;
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    auto scope = RenderTargetScope::begin(backend::Runtime::immediate(),
                                          renderScopeDescriptor(gbuffer, AttachmentLoadOperation::Clear));
    if (!scope) {
        VERNON_PANIC("Failed to begin geometry pass: {}", scope.unwrap_err());
    }
    shader.shaderBind();
    // camera setup
    shader.SetUniformLocation(camera->projection().data(), UniformType::Matrix4, 1, "projection");
    shader.SetUniformLocation(camera->view().data(), UniformType::Matrix4, 1, "view");
    shader.SetUniformLocation(model.data(), UniformType::Matrix4, 1, "model");
    // setup shadow map
    int shadow_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&shadow_sampler, UniformType::Sampler2D, 1, "ShadowMap");
    shadow_pass->getShadowTexture(0).bindTexture(GL_TEXTURE0 + shadow_sampler);
    auto light = shadow_pass->light();
    LightType light_type = light->type();
    shader.SetUniformLocation(&light_type, UniformType::Int, 1, "light.type");
    shader.SetUniformLocation(light->direction().data(), UniformType::Vector3, 1, "light.direction");
    shader.SetUniformLocation(light->radiance().data(), UniformType::Vector3, 1, "light.radiance");
    shader.SetUniformLocation(shadow_pass->lightVP(0).data(), UniformType::Matrix4, 1, "lightMVP");

    int albedo_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&albedo_sampler, UniformType::Sampler2D, 1, "Kd");

    int normal_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&normal_sampler, UniformType::Sampler2D, 1, "Nt");

    // TODO: migrate to MeshPreProcessor-based rendering
    shader.shaderRelease();
    auto finished = scope.unwrap().finish();
    if (!finished) {
        VERNON_PANIC("Failed to finish geometry pass: {}", finished.unwrap_err());
    }
}

LightingPass::LightingPass(RenderContext *ctx, const std::shared_ptr<GeometryPass> &gpass)
    : RenderPass("Light Pass"), geometry_pass(gpass), context(ctx) {
    shader.shaderInit(vernon_base_dir + "Vernon/shaders/deferred_shading/shading.vert",
                      vernon_base_dir + "Vernon/shaders/deferred_shading/shading.frag");
    stencil_shader.shaderInit(vernon_base_dir + "Vernon/shaders/deferred_shading/light_attenua.vert",
                              vernon_base_dir + "Vernon/shaders/deferred_shading/light_attenua.frag");
    dir_light_shader.shaderInit(vernon_base_dir + "Vernon/shaders/deferred_shading/direction_light.vert",
                                vernon_base_dir + "Vernon/shaders/deferred_shading/direction_light.frag");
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
            // geometry::PolygonMesh *mesh = sl->attenuationGeometry();
            // light_render_group[i].addGroup(mesh, mesh->getMaterialGroup().begin()->second);
        } else if (auto pl = std::dynamic_pointer_cast<PointLight>(derferred_lights[i])) {
            // geometry::PolygonMesh *mesh = pl->attenuationGeometry();
            // light_render_group[i].addGroup(mesh, mesh->getMaterialGroup().begin()->second);
        }
    }
}

void LightingPass::derferredLightShading(int light_index) {
    // shading pass
    Scene *scene = context->scene;
    std::shared_ptr<Camera> camera = scene->getActiveCamera();

    shader.shaderBind();
    shader.SetUniformLocation(camera->projection().data(), UniformType::Matrix4, 1, "projection");
    shader.SetUniformLocation(camera->view().data(), UniformType::Matrix4, 1, "view");
    shader.SetUniformLocation(camera->position().data(), UniformType::Matrix4, 1, "cameraPos");
    // light setup
    LightType light_type = derferred_lights[light_index]->type();
    shader.SetUniformLocation(&light_type, UniformType::Int, 1, "light.type");
    if (auto sl = std::dynamic_pointer_cast<SpotLight>(derferred_lights[light_index])) {
        shader.SetUniformLocation(sl->position().data(), UniformType::Vector3, 1, "light.position");
        shader.SetUniformLocation(sl->direction().data(), UniformType::Vector3, 1, "light.direction");
        shader.SetUniformLocation(sl->intensity().data(), UniformType::Vector3, 1, "light.intensity");
        shader.SetUniformLocation(&sl->inner(), UniformType::Float, 1, "light.cutoff");
        shader.SetUniformLocation(&sl->outer(), UniformType::Float, 1, "light.outer_cutoff");
        shader.SetUniformLocation(&sl->attenuation().constant, UniformType::Float, 1, "light.constant");
        shader.SetUniformLocation(&sl->attenuation().linear, UniformType::Float, 1, "light.linear");
        shader.SetUniformLocation(&sl->attenuation().quadratic, UniformType::Float, 1, "light.quadratic");
    } else if (auto pl = std::dynamic_pointer_cast<PointLight>(derferred_lights[light_index])) {
        shader.SetUniformLocation(pl->position().data(), UniformType::Vector3, 1, "light.position");
        shader.SetUniformLocation(pl->intensity().data(), UniformType::Vector3, 1, "light.intensity");
        shader.SetUniformLocation(&pl->attenuation().constant, UniformType::Float, 1, "light.constant");
        shader.SetUniformLocation(&pl->attenuation().linear, UniformType::Float, 1, "light.linear");
        shader.SetUniformLocation(&pl->attenuation().quadratic, UniformType::Float, 1, "light.quadratic");
    }
    int albedo_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&albedo_sampler, UniformType::Sampler2D, 1, "albedoMap");
    geometry_pass->albedoTexture().bindTexture(GL_TEXTURE0 + albedo_sampler);

    int pos_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&pos_sampler, UniformType::Sampler2D, 1, "positionMap");
    geometry_pass->positionTexture().bindTexture(GL_TEXTURE0 + pos_sampler);

    int normal_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&normal_sampler, UniformType::Sampler2D, 1, "normalMap");
    geometry_pass->normalTexture().bindTexture(GL_TEXTURE0 + normal_sampler);

    int shadow_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&shadow_sampler, UniformType::Sampler2D, 1, "shadowMap");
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
    // glDrawElements(GL_TRIANGLES, light_render_group[light_index].triangle_index_buffer.size(),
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
    dir_light_shader.SetUniformLocation(camera->projection().data(), UniformType::Matrix4, 1, "projection");
    dir_light_shader.SetUniformLocation(camera->view().data(), UniformType::Matrix4, 1, "view");
    dir_light_shader.SetUniformLocation(camera->position().data(), UniformType::Matrix4, 1, "cameraPos");

    LightType light_type = light->type();
    dir_light_shader.SetUniformLocation(&light_type, UniformType::Int, 1, "light.type");
    dir_light_shader.SetUniformLocation(light->direction().data(), UniformType::Vector3, 1, "light.direction");
    dir_light_shader.SetUniformLocation(light->radiance().data(), UniformType::Vector3, 1, "light.radiance");

    int albedo_sampler = dir_light_shader.allocateSamplerID();
    dir_light_shader.SetUniformLocation(&albedo_sampler, UniformType::Sampler2D, 1, "albedoMap");
    geometry_pass->albedoTexture().bindTexture(GL_TEXTURE0 + albedo_sampler);

    int pos_sampler = dir_light_shader.allocateSamplerID();
    dir_light_shader.SetUniformLocation(&pos_sampler, UniformType::Sampler2D, 1, "positionMap");
    geometry_pass->positionTexture().bindTexture(GL_TEXTURE0 + pos_sampler);

    int normal_sampler = dir_light_shader.allocateSamplerID();
    dir_light_shader.SetUniformLocation(&normal_sampler, UniformType::Sampler2D, 1, "normalMap");
    geometry_pass->normalTexture().bindTexture(GL_TEXTURE0 + normal_sampler);

    int shadow_sampler = dir_light_shader.allocateSamplerID();
    dir_light_shader.SetUniformLocation(&shadow_sampler, UniformType::Sampler2D, 1, "shadowMap");
    geometry_pass->visibilityTexture().bindTexture(GL_TEXTURE0 + shadow_sampler);

    renderQuad();
    dir_light_shader.shaderRelease();
    glDisable(GL_BLEND);
}

void LightingPass::render() {
    Scene *scene = context->scene;
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    // copy depth from gbuffer to shading buffer
    const RenderTarget &target = scene->renderTarget();
    int width = target.width();
    int height = target.height();
    auto lights = scene->getLights();
    auto source_depth = geometry_pass->depthTexture().deviceViewHandle();
    auto destination_depth = target.depth().deviceViewHandle();
    if (!source_depth || !destination_depth) {
        VERNON_PANIC("Failed to resolve deferred depth targets");
    }
    auto copied =
        backend::Runtime::immediate().copyDepth(source_depth.unwrap(), destination_depth.unwrap(), width, height);
    if (!copied) {
        VERNON_PANIC("Failed to copy deferred depth: {}", copied.unwrap_err());
    }
    RenderScopeDescriptor scope_descriptor =
        renderScopeDescriptor(target, AttachmentLoadOperation::Preserve, AttachmentStoreOperation::Preserve);
    for (RenderColorAttachment &color : scope_descriptor.colors) {
        color.load_operation = AttachmentLoadOperation::Clear;
    }
    auto scope = RenderTargetScope::begin(backend::Runtime::immediate(), std::move(scope_descriptor));
    if (!scope) {
        VERNON_PANIC("Failed to begin deferred lighting pass: {}", scope.unwrap_err());
    }

    int size = derferred_lights.size();
    glDepthMask(GL_FALSE);
    glEnable(GL_STENCIL_TEST);

    for (int i = 0; i < size; ++i) {
        // stencil pass
        stencil_shader.shaderBind();
        stencil_shader.SetUniformLocation(camera->projection().data(), UniformType::Matrix4, 1, "projection");
        stencil_shader.SetUniformLocation(camera->view().data(), UniformType::Matrix4, 1, "view");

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
        // glDrawElements(GL_TRIANGLES, light_render_group[i].triangle_index_buffer.size(),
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
    auto finished = scope.unwrap().finish();
    if (!finished) {
        VERNON_PANIC("Failed to finish deferred lighting pass: {}", finished.unwrap_err());
    }
}

} // namespace render
} // namespace vernon

#include "forward_shading.h"
#include "env.h"
#include "logger/logger.h"
#include "scene/scene.h"

namespace Vernon {
namespace Render {

ForwardShading::ForwardShading(RenderContext *ctx, const std::shared_ptr<SurfaceMeshPass> &mesh_pass)
    : RenderPass("Forward Shading"), _mesh_pass(mesh_pass), context(ctx) {}

void ForwardShading::render() { _mesh_pass->render(); }

// surface mesh forward implement

ForwardPass::ForwardPass(RenderContext *ctx, MeshManager *mesh_manager, const Utils::Port &light_mvp,
                         const Utils::Port &shadow)
    : RenderPass("Forward Pass", light_mvp, shadow), context(ctx), mesh_manager(mesh_manager),
      lightMVP(light_mvp.get<std::vector<Eigen::Matrix4f>>()),
      shadow_map(shadow.get<std::vector<Render::Texture2D>>()) {}

void ForwardPass::render() {
    // render opaque first
    for (auto &group : mesh_manager->opaqueGroups()) {
        // std::cout << "material:"<<group.second.material->name()<<std::endl;
        renderFace(group.second);
    }
    // render transparent object from back to front
    for (auto &sorted : sorted_transparent_groups) {
        renderFace(mesh_manager->transparentGroups().at(sorted.second));
    }
}

void ForwardPass::sortTransparent() {
    auto &camera = context->scene->getActiveCamera();
    for (auto &mesh : mesh_manager->getMeshes()) {
        auto &mg = mesh->materialGroup();
        Eigen::Vector3f ndc_pos = camera->worldSpaceToNDCSpace(mesh->center());
        for (auto it = mg.begin(); it != mg.end(); ++it) {
            const Material *raw_mat = it->second.material.read();
            auto id = it->second.material.id().value();
            if (raw_mat->isTransparent()) {
                /// deeper object render first, ndc space 1.0 is most far away from camera, -1.0 is most near
                /// from camera
                sorted_transparent_groups.insert({1.0 - ndc_pos.z(), id});
            }
        }
    }
}

void ForwardPass::renderMaterialFace(Shader &shader, RenderCommandEmitter &emitter, const Eigen::Matrix4f &model) {
    shader.SetUniformLocation(model.data(), MATRIX4x4, 1, "model");

    std::unordered_map<Geometry::VertexAttrTag, int, Geometry::VertexAttrTag::Hash> locations;
    locations[Geometry::VertexAttrTag{Geometry::VertexAttrTag::Position}] = 0;
    locations[Geometry::VertexAttrTag{Geometry::VertexAttrTag::Normal}] = 1;
    locations[Geometry::VertexAttrTag{Geometry::VertexAttrTag::UV2}] = 2;

    emitter.bindVertexAttrs(locations);
    emitter.drawCall(DrawMode::Triangles);
    emitter.unbindVertexAttrs();
}

void ForwardPass::renderFace(MaterialRenderGroup &group) {
    Scene *scene = context->scene;
    auto &camera = scene->getActiveCamera();

    Material *material = group.material;

    Shader &shader = material->shader;
    shader.shaderBind();
    // setup light camera

    shader.SetUniformLocation(&group.transparency, SCALAR_FLOAT, 1, "transparency");

    if (lightMVP) {
        shader.SetUniformLocation(lightMVP->at(0).data(), MATRIX4x4, 1, "lightMVP");
    }
    // shadowmap parameter bind
    if (shadow_map) {
        int shadow_map_slice = shadow_map->size();
        shader.SetUniformLocation(&shadow_map_slice, SCALAR_INT, 1, "cascaded_level");
        for (int slice_id = 0; slice_id < shadow_map_slice; ++slice_id) {
            int shadow_map_sampler = shader.allocateSamplerID();
            shader.SetUniformLocation(&shadow_map_sampler, SAMPLER2D, 1, Utils::format("shadowMap[{}]", slice_id));
            // Utils::println("shadow texture id={}", shadow_map->at(slice_id).textureId());
            shadow_map->at(slice_id).bindTexture(GL_TEXTURE0 + shadow_map_sampler);
        }
    }
    int i = 0;
    shader.SetUniformLocation(&i, SCALAR_INT, 1, "light_id");
    // camera parameter bind
    shader.SetUniformLocation(camera->projection().data(), MATRIX4x4, 1, "projection");
    shader.SetUniformLocation(camera->view().data(), MATRIX4x4, 1, "view");
    shader.SetUniformLocation(camera->position().data(), VECTOR3, 1, "cameraPos");

    int max_light_num = 4;
    // light parameter bind
    int light_num = std::min<int>(max_light_num, scene->getLights().size());
    shader.SetUniformLocation(&light_num, SCALAR_INT, 1, "light_num");
    for (auto &light : scene->getLights()) {
        if (i >= max_light_num)
            break;
        LightType light_type = light->type();
        shader.SetUniformLocation(&light_type, SCALAR_INT, 1, Utils::format("lights[{}].type", i));
        if (auto dl = std::dynamic_pointer_cast<DirectionalLight>(light)) {
            // shader.SetUniformLocation(camera->direction.data(), VECTOR3, 1, "lightDir");
            shader.SetUniformLocation(dl->direction().data(), VECTOR3, 1, Utils::format("lights[{}].direction", i));
            shader.SetUniformLocation(dl->radiance().data(), VECTOR3, 1, Utils::format("lights[{}].radiance", i));
        } else if (auto sl = std::dynamic_pointer_cast<SpotLight>(light)) {
            shader.SetUniformLocation(sl->position().data(), VECTOR3, 1, Utils::format("lights[{}].position", i));
            shader.SetUniformLocation(sl->direction().data(), VECTOR3, 1, Utils::format("lights[{}].direction", i));
            shader.SetUniformLocation(sl->intensity().data(), VECTOR3, 1, Utils::format("lights[{}].intensity", i));
            shader.SetUniformLocation(&sl->inner(), SCALAR_FLOAT, 1, Utils::format("lights[{}].cutoff", i));
            shader.SetUniformLocation(&sl->outer(), SCALAR_FLOAT, 1, Utils::format("lights[{}].outer_cutoff", i));
            shader.SetUniformLocation(&sl->attenuation().constant, SCALAR_FLOAT, 1,
                                      Utils::format("lights[{}].constant", i));
            shader.SetUniformLocation(&sl->attenuation().linear, SCALAR_FLOAT, 1,
                                      Utils::format("lights[{}].linear", i));
            shader.SetUniformLocation(&sl->attenuation().quadratic, SCALAR_FLOAT, 1,
                                      Utils::format("lights[{}].quadratic", i));
        } else if (auto pl = std::dynamic_pointer_cast<PointLight>(light)) {
            shader.SetUniformLocation(pl->position().data(), VECTOR3, 1, Utils::format("lights[{}].position", i));
            shader.SetUniformLocation(pl->intensity().data(), VECTOR3, 1, Utils::format("lights[{}].intensity", i));
            shader.SetUniformLocation(&pl->attenuation().constant, SCALAR_FLOAT, 1,
                                      Utils::format("lights[{}].constant", i));
            shader.SetUniformLocation(&pl->attenuation().linear, SCALAR_FLOAT, 1,
                                      Utils::format("lights[{}].linear", i));
            shader.SetUniformLocation(&pl->attenuation().quadratic, SCALAR_FLOAT, 1,
                                      Utils::format("lights[{}].quadratic", i));
        }
        ++i;
    }

    material->loadUniformData();
    // render static group
    renderMaterialFace(shader, group.static_render_emmiter, Eigen::Matrix4f::Identity());
    for (auto &dyn_group : group.dynamic_render_emmiter) {
        renderMaterialFace(shader, dyn_group.second, group.getTransform(dyn_group.first));
    }

    shader.shaderRelease();
}

} // namespace Render
} // namespace Vernon
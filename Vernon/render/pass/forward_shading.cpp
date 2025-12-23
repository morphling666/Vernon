#include "forward_shading.h"
#include "env.h"
#include "logger/logger.h"
#include "scene/scene.h"

namespace vernon {
namespace render {

// surface mesh forward implement

ForwardPass::ForwardPass(RenderContext *ctx, SurfaceMeshPass *mesh_manager, const utils::Port &light_mvp,
                         const utils::Port &shadow)
    : RenderPass("Forward Pass", light_mvp, shadow), context(ctx), mesh_manager(mesh_manager),
      lightMVP(light_mvp.get<std::vector<Eigen::Matrix4f>>()),
      shadow_map(shadow.get<std::vector<render::Texture2D>>()) {}

void ForwardPass::render() {
    // render opaque first
    for (auto &group : mesh_manager->opaqueGroups()) {
        // std::cout << "material:"<<group.second.material->name()<<std::endl;
        renderFace(group.second);
    }
    // render transparent object from back to front, use instance=1 when rendering transparent objects
    for (auto &sorted : sorted_transparent_groups) {
        renderFace(mesh_manager->transparentGroups().at(sorted.second));
    }
}

/// TODO: fix sort logic
void ForwardPass::sortTransparent() {
    auto &camera = context->scene->getActiveCamera();
    // for (auto &group : mesh_manager->transparentGroups()) {
    //     for (const auto &comp : group.second.instance_map) {
    //         Eigen::Vector3f ndc_pos = camera->worldSpaceToNDCSpace(comp.first->center());
    //         sorted_transparent_groups.insert({1.0 - ndc_pos.z(), group.first});
    //     }
    // }
}

void ForwardPass::renderMaterialFace(Shader &shader, RenderCommandEmitter &emitter,
                                     const std::vector<Eigen::Matrix4f> &transforms) {
    if (emitter.empty()) {
        return;
    }
    /// TODO: use instance if transform num > 1
    // shader.SetUniformLocation(transforms[0].data(), MATRIX4x4, 1, "model");
    emitter.updateInstanceData(shader.getProgramID(), transforms);

    std::unordered_map<VertexAttrTag, int> locations;
    locations[VertexAttrTag{VertexAttrTag::Position}] = 0;
    locations[VertexAttrTag{VertexAttrTag::Normal}] = 1;
    locations[VertexAttrTag{VertexAttrTag::UV2}] = 2;

    emitter.bindVertexAttrs(shader.getProgramID(), locations);
    emitter.drawCall(DrawMode::Triangles, transforms.size());
}

void ForwardPass::renderFace(MaterialRenderGroup &group) {
    Scene *scene = context->scene;
    auto &camera = scene->getActiveCamera();

    Material *material = group.getMateral();

    Shader &shader = material->shader;
    shader.shaderBind();
    // setup light camera

    shader.SetUniformLocation(&group.getTransparent(), SCALAR_FLOAT, 1, "transparency");

    if (lightMVP) {
        shader.SetUniformLocation(lightMVP->at(0).data(), MATRIX4x4, 1, "lightMVP");
    }
    // shadowmap parameter bind
    if (shadow_map) {
        int shadow_map_slice = shadow_map->size();
        shader.SetUniformLocation(&shadow_map_slice, SCALAR_INT, 1, "cascaded_level");
        for (int slice_id = 0; slice_id < shadow_map_slice; ++slice_id) {
            int shadow_map_sampler = shader.allocateSamplerID();
            shader.SetUniformLocation(&shadow_map_sampler, SAMPLER2D, 1, utils::format("shadowMap[{}]", slice_id));
            // utils::println("shadow texture id={}", shadow_map->at(slice_id).textureId());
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
        shader.SetUniformLocation(&light_type, SCALAR_INT, 1, utils::format("lights[{}].type", i));
        if (auto dl = std::dynamic_pointer_cast<DirectionalLight>(light)) {
            // shader.SetUniformLocation(camera->direction.data(), VECTOR3, 1, "lightDir");
            shader.SetUniformLocation(dl->direction().data(), VECTOR3, 1, utils::format("lights[{}].direction", i));
            shader.SetUniformLocation(dl->radiance().data(), VECTOR3, 1, utils::format("lights[{}].radiance", i));
        } else if (auto sl = std::dynamic_pointer_cast<SpotLight>(light)) {
            shader.SetUniformLocation(sl->position().data(), VECTOR3, 1, utils::format("lights[{}].position", i));
            shader.SetUniformLocation(sl->direction().data(), VECTOR3, 1, utils::format("lights[{}].direction", i));
            shader.SetUniformLocation(sl->intensity().data(), VECTOR3, 1, utils::format("lights[{}].intensity", i));
            shader.SetUniformLocation(&sl->inner(), SCALAR_FLOAT, 1, utils::format("lights[{}].cutoff", i));
            shader.SetUniformLocation(&sl->outer(), SCALAR_FLOAT, 1, utils::format("lights[{}].outer_cutoff", i));
            shader.SetUniformLocation(&sl->attenuation().constant, SCALAR_FLOAT, 1,
                                      utils::format("lights[{}].constant", i));
            shader.SetUniformLocation(&sl->attenuation().linear, SCALAR_FLOAT, 1,
                                      utils::format("lights[{}].linear", i));
            shader.SetUniformLocation(&sl->attenuation().quadratic, SCALAR_FLOAT, 1,
                                      utils::format("lights[{}].quadratic", i));
        } else if (auto pl = std::dynamic_pointer_cast<PointLight>(light)) {
            shader.SetUniformLocation(pl->position().data(), VECTOR3, 1, utils::format("lights[{}].position", i));
            shader.SetUniformLocation(pl->intensity().data(), VECTOR3, 1, utils::format("lights[{}].intensity", i));
            shader.SetUniformLocation(&pl->attenuation().constant, SCALAR_FLOAT, 1,
                                      utils::format("lights[{}].constant", i));
            shader.SetUniformLocation(&pl->attenuation().linear, SCALAR_FLOAT, 1,
                                      utils::format("lights[{}].linear", i));
            shader.SetUniformLocation(&pl->attenuation().quadratic, SCALAR_FLOAT, 1,
                                      utils::format("lights[{}].quadratic", i));
        }
        ++i;
    }

    material->loadUniformData();
    // render static group
    // for (auto &instance : group.instance_map) {
    //     /// TODO: handle transparent group, only use instance=1
    //     std::vector<Eigen::Matrix4f> transforms;
    //     for (const auto &comp : group.instance_map[instance.first]) {
    //         transforms.emplace_back(comp->model());
    //     }
    //     for (const auto &group_name : group.mesh_groups[instance.first]) {
    //         renderMaterialFace(shader, mesh_manager->getEmitter(instance.first, group_name), transforms);
    //     }
    // }
    for (const auto &[mesh, gnames] : group.getInstanceMap()) {
        for (const auto &gname : gnames) {
            auto &emitter = mesh_manager->getEmitter(mesh, gname);
            renderMaterialFace(shader, emitter, {});
        }
    }

    shader.shaderRelease();
}

} // namespace render
} // namespace vernon
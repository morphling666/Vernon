#include "coord_shading.h"
#include "scene/scene.h"

namespace vernon::render {

CoordinatorRenderPass::CoordinatorRenderPass(RenderContext *context, Coordinator *coord)
    : RenderPass("Coordinator Pass"), ctx_(context), coord_(coord) {
    mesh_pass_.addObject(coord_);
}

void CoordinatorRenderPass::render() {

    for (auto &group : mesh_pass_.opaqueGroups()) {
        renderFace(group.second);
    }
}

void CoordinatorRenderPass::renderFace(MaterialRenderGroup &group) {
    Scene *scene = ctx_->scene;
    auto &camera = scene->getActiveCamera();

    float epsilon = 1e-8;
    Eigen::Vector3f origin_proj = camera->worldSpaceToNDCSpace(coord_->worldOrigin());
    Eigen::Vector3f up_proj = camera->worldSpaceToNDCSpace(coord_->worldOrigin() + camera->v());
    Eigen::Vector3f dir = up_proj - origin_proj;
    float factor = 0.5 / (dir.y() + epsilon);
    utils::Frame3f new_frame = coord_->frame();
    new_frame.localScale() = Eigen::Vector3f::Constant(factor);
    coord_->alignFrame(new_frame);

    Material *material = group.getMateral();

    Shader &shader = material->shader;
    shader.shaderBind();
    // camera parameter bind
    shader.SetUniformLocation(camera->projection().data(), MATRIX4x4, 1, "projection");
    shader.SetUniformLocation(camera->view().data(), MATRIX4x4, 1, "view");

    material->loadUniformData();

    const auto &visible_comps = coord_->visibleComponents();
    // render static group
    // for (auto &instance : group.instance_map) {
    //     /// TODO: get transform from surface mesh component
    //     std::vector<Eigen::Matrix4f> transforms;
    //     for (const auto &comp : group.instance_map[instance.first]) {
    //         const auto *mesh = static_cast<const NonDeformableMeshComponent *>(comp);
    //         if (visible_comps.count(mesh)) {
    //             transforms.emplace_back(comp->model());
    //         }
    //     }
    //     if (transforms.size()) {
    //         for (const auto &group_name : group.mesh_groups[instance.first]) {
    //             renderMaterialFace(shader, mesh_pass_.getEmitter(instance.first, group_name), transforms);
    //         }
    //     }
    // }

    shader.shaderRelease();
}

void CoordinatorRenderPass::renderMaterialFace(Shader &shader, RenderCommandEmitter &emitter,
                                               const std::vector<Eigen::Matrix4f> &transforms) {
    if (emitter.empty()) {
        return;
    }
    /// TODO: use instance if transform num > 1
    // shader.SetUniformLocation(transforms[0].data(), MATRIX4x4, 1, "model");
    emitter.updateInstanceData(shader.getProgramID(), transforms);

    std::unordered_map<VertexAttrTag, int> locations;
    locations[VertexAttrTag{VertexAttrTag::Position}] = 0;
    // locations[VertexAttrTag{VertexAttrTag::Normal}] = 1;

    emitter.bindVertexAttrs(shader.getProgramID(), locations);
    emitter.drawCall(DrawMode::Triangles, transforms.size());
}

} // namespace vernon::render
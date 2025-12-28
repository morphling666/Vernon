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
    mesh_pass_.clearVisibleData();
    for (const auto &comp : visible_comps) {
        mesh_pass_.addVisibleComponent(comp);
    }
    mesh_pass_.buildVisibleData();
    // render static group
    for (const auto &[mesh, ids] : group.getVisibleInstance()) {
        usize instance_count = group.getVisibleInstanceNum(mesh);
        for (auto &[gname, emitter] : group.getEmitter(mesh)) {
            renderMaterialFace(shader, emitter, ids, instance_count);
        }
    }

    shader.shaderRelease();
}

void CoordinatorRenderPass::renderMaterialFace(Shader &shader, RenderCommandEmitter &emitter,
                                               const std::vector<u32> &ids, usize instance_count) {
    if (emitter.empty()) {
        return;
    }
    std::vector<ShaderInput> inputs(2);
    inputs[0] = ShaderInput{VertexAttrTag(VertexAttrTag::Position), 0, 1};
    for (const auto &id : ids) {
        inputs[1] = ShaderInput{VertexAttrTag(VertexAttrTag::Transform, id), 2, 1};
        emitter.bindVertexAttrs(shader.getProgramID(), inputs);
        emitter.drawCall(DrawMode::Triangles, instance_count);
    }
}

} // namespace vernon::render
#include "coord_shading.h"
#include "scene/scene.h"

namespace vernon::render {

CoordinatorRenderPass::CoordinatorRenderPass(RenderContext *context, Coordinator *coord)
    : RenderPass("Coordinator Pass"), ctx_(context), coord_(coord) {
    mesh_pass_.addObject(coord_);
}

void CoordinatorRenderPass::render() {
    // mode change,only render visible one
    if (mode_ != coord_->getMode()) {
        const auto &visible_comps = coord_->visibleComponents();
        mesh_pass_.clearInstanceData();
        for (const auto &comp : visible_comps) {
            mesh_pass_.addInstanceComponent(comp);
        }
        mesh_pass_.buildInstanceData();
        // mode_ = coord_->getMode();
    }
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

    // render static group
    for (const auto &[mesh, bos] : group.getInstanceBatch()) {
        usize instance_count = group.getInstanceBatchNum(mesh);
        for (auto &[gname, emitter] : group.getEmitter(mesh)) {
            renderMaterialFace(shader, emitter, bos, instance_count);
        }
    }

    shader.shaderRelease();
}

void CoordinatorRenderPass::renderMaterialFace(Shader &shader, RenderCommandEmitter &emitter,
                                               const std::vector<StreamBufferObject> &bos, usize instance_count) {
    if (emitter.empty()) {
        return;
    }
    std::vector<ShaderInput> inputs(2);
    inputs[0] = ShaderInput{VertexAttrTag(VertexAttrTag::Position), 0, 1};
    for (u32 id = 0; id < bos.size(); id++) {
        inputs[1] = ShaderInput{VertexAttrTag(VertexAttrTag::Transform, id), 1, 4};
        emitter.bindVertexAttrs(shader.getProgramID(), inputs);
        emitter.drawCall(DrawMode::Triangles, instance_count);
    }
}

} // namespace vernon::render
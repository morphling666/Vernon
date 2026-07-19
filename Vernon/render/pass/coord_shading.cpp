#include "coord_shading.h"
#include "asset/asset_service.h"
#include "scene/scene.h"

namespace vernon::render {

CoordinatorRenderPass::CoordinatorRenderPass(RenderContext *context, Coordinator *coord)
    : RenderPass("Coordinator Pass"), ctx_(context), coord_(coord) {
    renderer_.addObject(coord_);
    preprocessor_.collectFromRenderer(&renderer_);
}

void CoordinatorRenderPass::updateCoordinatorScale() {
    Scene *scene = ctx_->scene;
    auto &camera = scene->getActiveCamera();

    float epsilon = 1e-8f;
    Eigen::Vector3f origin_proj = camera->worldSpaceToNDCSpace(coord_->worldOrigin());
    Eigen::Vector3f up_proj = camera->worldSpaceToNDCSpace(coord_->worldOrigin() + camera->v());
    Eigen::Vector3f dir = up_proj - origin_proj;
    float factor = 0.5f / (dir.y() + epsilon);
    utils::Frame3f new_frame = coord_->frame();
    new_frame.localScale() = Eigen::Vector3f::Constant(factor);
    coord_->alignFrame(new_frame);
}

void CoordinatorRenderPass::render() {
    if (mode_ != coord_->getMode()) {
        const auto &visible_comps = coord_->visibleComponents();
        std::vector<const Primitive3f *> visible(visible_comps.begin(), visible_comps.end());
        preprocessor_.setVisibleComponents(visible);
        preprocessor_.buildInstanceBuffers();
        mode_ = coord_->getMode();
    }

    updateCoordinatorScale();

    // Rebuild instance buffers after scale update
    const auto &visible_comps = coord_->visibleComponents();
    std::vector<const Primitive3f *> visible(visible_comps.begin(), visible_comps.end());
    preprocessor_.setVisibleComponents(visible);
    preprocessor_.buildInstanceBuffers();

    for (const auto &batch : preprocessor_.opaqueDrawList()) {
        renderBatch(batch);
    }
}

void CoordinatorRenderPass::renderBatch(const DrawBatch &batch) {
    const Material *material = batch.key.material;
    if (!material)
        return;

    Scene *scene = ctx_->scene;
    auto &camera = scene->getActiveCamera();

    Shader &shader = *asset::AssetService::load<Shader>("DefaultEdge").unwrap();
    shader.shaderBind();
    shader.SetUniformLocation(camera->projection().data(), UniformType::Matrix4, 1, "projection");
    shader.SetUniformLocation(camera->view().data(), UniformType::Matrix4, 1, "view");

    material->loadUniformData(shader);

    if (batch.emitter && !batch.emitter->empty() && batch.instance_bos) {
        std::vector<ShaderInput> inputs(2);
        inputs[0] = ShaderInput{VertexAttrTag(VertexAttrTag::Position), 0, 1};
        for (u32 id = 0; id < batch.instance_bos->size(); ++id) {
            inputs[1] = ShaderInput{VertexAttrTag(VertexAttrTag::Transform, id), 1, 4};
            batch.emitter->bindVertexAttrs(shader.getProgramID(), inputs);
            batch.emitter->drawCall(batch.draw_mode, batch.instance_count);
        }
    }

    shader.shaderRelease();
}

} // namespace vernon::render

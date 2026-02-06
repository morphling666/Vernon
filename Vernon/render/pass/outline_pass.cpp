#include "outline_pass.h"
#include "backends/OpenGL/opengl_impl.h"
#include "env.h"
#include "render/camera.h"
#include "scene/scene.h"

namespace vernon::render {
OutlinePass::OutlinePass(RenderContext *content, SurfaceMeshInstanceRenderer *renderer, Eigen::Vector3f color)
    : RenderPass("Outline Pass"), ctx_(content), renderer_(renderer), color_(std::move(color)) {
    shader_.shaderInit(vernon_base_dir + "shaders/highlight/outline.vert",
                       vernon_base_dir + "shaders/highlight/outline.frag");
}

void OutlinePass::setColor(Eigen::Vector3f color) { color_ = std::move(color); }

void OutlinePass::addObject(Object *obj) {
    obj->geometries().visit([this](auto &&comp) { comps_[comp] = comp->getMesh(); });
}

void OutlinePass::clear() { comps_.clear(); }

float getWorldPerPixel(float depth, Camera *camera) {
    if (auto *persp = dynamic_cast<PerspectiveCamera *>(camera)) {
        return 2.0f * depth * std::tan(persp->fov() * 0.5f) / persp->height();
    }
    return 1.0;
}

void OutlinePass::render() {
    Scene *scene = ctx_->scene;
    auto camera = scene->getActiveCamera();

    glEnable(GL_CULL_FACE);
    glCullFace(GL_FRONT);

    glDepthMask(GL_FALSE);

    shader_.shaderBind();

    float outline_pixels = 3.0f;
    float depth = (scene->getBoundBox().center() - camera->position()).norm();
    float world_per_pixel = getWorldPerPixel(depth, camera.get());
    float outline_world = outline_pixels * world_per_pixel;

    shader_.SetUniformLocation(camera->projection().data(), MATRIX4x4, 1, "projection");
    shader_.SetUniformLocation(camera->view().data(), MATRIX4x4, 1, "view");
    shader_.SetUniformLocation(color_.data(), UniformType::VECTOR3, 1, "color");
    shader_.SetUniformLocation(&outline_world, UniformType::SCALAR_FLOAT, 1, "outline_width");

    // render opaque first
    for (auto &group : renderer_->opaqueGroups()) {
        // std::cout << "material:"<<group.second.material->name()<<std::endl;
        renderFace(group.second);
    }
    // render transparent object from back to front
    for (auto &group : renderer_->transparentGroups()) {
        renderFace(group.second);
    }

    shader_.shaderRelease();

    glDisable(GL_CULL_FACE);

    glDepthMask(GL_TRUE);
}

void OutlinePass::renderMaterialFace(Shader &shader, RenderCommandEmitter &emitter,
                                     const std::vector<StreamBufferObject> &bos, usize instance_count) {
    std::vector<ShaderInput> inputs(3);
    inputs[0] = ShaderInput{VertexAttrTag(VertexAttrTag::Position), 0, 1};
    inputs[1] = ShaderInput{VertexAttrTag(VertexAttrTag::Normal), 1, 1};
    for (u32 id = 0; id < bos.size(); id++) {
        inputs[2] = ShaderInput{VertexAttrTag(VertexAttrTag::Transform, id), 2, 4};
        emitter.bindVertexAttrs(shader.getProgramID(), inputs);
        emitter.drawCall(DrawMode::Triangles, instance_count);
    }
}

void OutlinePass::renderFace(MaterialRenderGroup &group) {
    // render static group
    // for (const auto &[comp, mesh] : comps_) {
    //     const auto &comps = group.getComponents(mesh);
    //     if (comps.count(comp)) {
    //         for (auto &[gname, emitter] : group.getEmitter(mesh)) {
    //             renderMaterialFace(shader_, emitter, {}, 1);
    //         }
    //     }
    // }
    for (const auto &[mesh, bos] : group.getInstanceBatch()) {
        usize instance_count = group.getInstanceBatchNum(mesh);
        for (auto &[gname, emitter] : group.getEmitter(mesh)) {
            renderMaterialFace(shader_, emitter, bos, instance_count);
        }
    }
}

} // namespace vernon::render
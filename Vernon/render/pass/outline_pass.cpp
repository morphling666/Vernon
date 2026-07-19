#include "outline_pass.h"
#include "backends/OpenGL/opengl_impl.h"
#include "env.h"
#include "mesh_preprocessor.h"
#include "render/camera.h"
#include "scene/scene.h"

namespace vernon::render {

OutlinePass::OutlinePass(RenderContext *content, MeshPreProcessor *preprocessor, Eigen::Vector3f color)
    : RenderPass("Outline Pass"), ctx_(content), preprocessor_(preprocessor), color_(std::move(color)) {
    shader_.shaderInit(vernon_base_dir + "Vernon/shaders/highlight/outline.vert",
                       vernon_base_dir + "Vernon/shaders/highlight/outline.frag");
}

void OutlinePass::setColor(Eigen::Vector3f color) { color_ = std::move(color); }

void OutlinePass::addObject(Object * /*obj*/) {
    // TODO: track selected objects for outline highlighting
}

void OutlinePass::clear() {}

static float getWorldPerPixel(float depth, Camera *camera) {
    if (auto *persp = dynamic_cast<PerspectiveCamera *>(camera)) {
        return 2.0f * depth * std::tan(persp->fov() * 0.5f) / persp->height();
    }
    return 1.0;
}

void OutlinePass::render() {
    if (!preprocessor_)
        return;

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

    shader_.SetUniformLocation(camera->projection().data(), UniformType::Matrix4, 1, "projection");
    shader_.SetUniformLocation(camera->view().data(), UniformType::Matrix4, 1, "view");
    shader_.SetUniformLocation(color_.data(), UniformType::Vector3, 1, "color");
    shader_.SetUniformLocation(&outline_world, UniformType::Float, 1, "outline_width");

    for (const auto &batch : preprocessor_->opaqueDrawList()) {
        if (batch.emitter && !batch.emitter->empty() && batch.instance_bos) {
            std::vector<ShaderInput> inputs(3);
            inputs[0] = ShaderInput{VertexAttrTag(VertexAttrTag::Position), 0, 1};
            inputs[1] = ShaderInput{VertexAttrTag(VertexAttrTag::Normal), 1, 1};
            for (u32 id = 0; id < batch.instance_bos->size(); ++id) {
                inputs[2] = ShaderInput{VertexAttrTag(VertexAttrTag::Transform, id), 2, 4};
                batch.emitter->bindVertexAttrs(shader_.getProgramID(), inputs);
                batch.emitter->drawCall(batch.draw_mode, batch.instance_count);
            }
        }
    }

    shader_.shaderRelease();

    glDisable(GL_CULL_FACE);
    glDepthMask(GL_TRUE);
}

} // namespace vernon::render
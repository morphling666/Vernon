#include "outline_pass.h"
#include "backends/OpenGL/opengl_impl.h"
#include "env.h"
#include "render/camera.h"
#include "scene/scene.h"

namespace vernon::render {
OutlinePass::OutlinePass(RenderContext *content, SurfaceMeshPass *mesh_pass, Eigen::Vector3f color)
    : RenderPass("Outline Pass"), ctx_(content), mesh_pass_(mesh_pass), color_(std::move(color)) {
    shader_.shaderInit(vernon_base_dir + "shaders/highlight/outline.vert",
                       vernon_base_dir + "shaders/highlight/outline.frag");
}

void OutlinePass::setColor(Eigen::Vector3f color) { color_ = std::move(color); }

void OutlinePass::addObject(Object *obj) { objects_.insert(obj); }

void OutlinePass::clear() { objects_.clear(); }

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
    for (auto &group : mesh_pass_->opaqueGroups()) {
        // std::cout << "material:"<<group.second.material->name()<<std::endl;
        renderFace(group.second);
    }
    // render transparent object from back to front
    for (auto &group : mesh_pass_->transparentGroups()) {
        renderFace(group.second);
    }

    shader_.shaderRelease();

    glDisable(GL_CULL_FACE);

    glDepthMask(GL_TRUE);
}

void OutlinePass::renderMaterialFace(Shader &shader, RenderCommandEmitter &emitter,
                                     const std::vector<Eigen::Matrix4f> &transforms) {
    /// TODO: use instance if transform num > 1
    // shader.SetUniformLocation(transforms[0].data(), MATRIX4x4, 1, "model");
    emitter.updateInstanceData(shader.getProgramID(), transforms);

    std::unordered_map<VertexAttrTag, int> locations;
    locations[VertexAttrTag{VertexAttrTag::Position}] = 0;
    locations[VertexAttrTag{VertexAttrTag::Normal}] = 1;

    emitter.bindVertexAttrs(shader.getProgramID(), locations);
    emitter.drawCall(DrawMode::Triangles, transforms.size());
}

void OutlinePass::renderFace(MaterialRenderGroup &group) {
    for (auto &instance : group.instance_map) {
        /// TODO: get transform from surface mesh component
        std::vector<Eigen::Matrix4f> transforms;
        for (const auto &comp : group.instance_map[instance.first]) {
            transforms.emplace_back(comp->model());
        }
        for (const auto &group_name : group.mesh_groups[instance.first]) {
            renderMaterialFace(shader_, mesh_pass_->getEmitter(instance.first, group_name), transforms);
        }
    }
}

} // namespace vernon::render
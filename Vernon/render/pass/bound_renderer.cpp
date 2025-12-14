#include "bound_renderer.h"
#include "scene/scene.h"

using namespace vernon::geometry;

namespace vernon::render {

BoundRenderPass::BoundRenderPass(Scene *scene) : RenderPass("Bound Pass") {}

void BoundRenderPass::addObject(Object *obj) {}

void BoundRenderPass::removeObject(Object *obj) {}

void BoundRenderPass::addBound(geometry::AxisAlignedBound3f *aabb, const MaterialCOW &material) {}

void BoundRenderPass::addBound(geometry::SphereBound3f *sphere, const MaterialCOW &material) {}

void BoundRenderPass::removeBound(geometry::AxisAlignedBound3f *aabb) {}

void BoundRenderPass::removeBound(geometry::SphereBound3f *sphere) {}

BVHRenderPass::BVHRenderPass(Scene *scene, utils::BVHTree *tree) : RenderPass("BVH Pass"), scene_(scene), tree_(tree) {
    updateBVH();
}

void BVHRenderPass::updateBVH() {
    tree_->traverse(nullptr, [this](const utils::BVHNode &node) { addAABBToDrawList(node.box); });
}

void BVHRenderPass::addAABBToDrawList(const geometry::AxisAlignedBound3f &aabb) {
    LineDrawList list;
    const auto &min_v = aabb.minVertex();
    const auto &max_v = aabb.maxVertex();
    Eigen::Vector3f left_front_bottom(min_v.x(), min_v.y(), -min_v.z());
    Eigen::Vector3f right_front_bottom(max_v.x(), min_v.y(), -min_v.z());
    Eigen::Vector3f right_back_bottom(max_v.x(), min_v.y(), -min_v.z());
    Eigen::Vector3f left_back_top(max_v.x(), min_v.y(), -min_v.z());
    Eigen::Vector3f left_front_top(max_v.x(), min_v.y(), -min_v.z());
    Eigen::Vector3f right_back_top(max_v.x(), min_v.y(), -min_v.z());
    // bottom lines
    list.addLine(min_v, left_front_bottom);
    list.addLine(left_front_bottom, right_front_bottom);
    list.addLine(right_front_bottom, right_back_bottom);
    list.addLine(right_back_bottom, min_v);
    // top lines
    list.addLine(left_back_top, left_front_top);
    list.addLine(left_front_top, max_v);
    list.addLine(max_v, right_back_top);
    list.addLine(right_back_top, left_back_top);
    // vertical lines
    list.addLine(min_v, left_back_top);
    list.addLine(left_front_bottom, left_front_top);
    list.addLine(right_front_bottom, max_v);
    list.addLine(right_back_bottom, right_back_top);
}

void BVHRenderPass::render() {
    Camera *camera = scene_->getActiveCamera().get();
    shader_.shaderBind();
    std::unordered_map<VertexAttrTag, int> locations;
    shader_.SetUniformLocation(camera->view().data(), UniformType::MATRIX4x4, 1, "view");
    shader_.SetUniformLocation(camera->projection().data(), UniformType::MATRIX4x4, 1, "projection");
    locations[VertexAttrTag{VertexAttrTag::Position}] = 0;
    emitter_.bindVertexAttrs(shader_.getProgramID(), locations);
    shader_.shaderRelease();
}

} // namespace vernon::render
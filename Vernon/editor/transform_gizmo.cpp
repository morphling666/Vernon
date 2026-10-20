#include "editor/transform_gizmo.h"

#include "imgui.h"

#include "ImGuizmo.h"

#include <unordered_set>

namespace vernon {
namespace {

/// The objects that move on their own: each of `objects` that does not descend from another of them.
std::vector<Object *> roots(const std::vector<Object *> &objects) {
    const std::unordered_set<const utils::Transform3f *> moving(objects.begin(), objects.end());
    std::vector<Object *> found;
    for (Object *object : objects) {
        bool carried = false;
        for (const utils::Transform3f *node = object->parent(); node != nullptr && !carried; node = node->parent()) {
            carried = moving.count(node) != 0;
        }
        if (!carried) {
            found.push_back(object);
        }
    }
    return found;
}

ImGuizmo::OPERATION imguizmoOperation(GizmoOperation operation) {
    switch (operation) {
    case GizmoOperation::Translate:
        return ImGuizmo::TRANSLATE;
    case GizmoOperation::Rotate:
        return ImGuizmo::ROTATE;
    case GizmoOperation::Scale:
        return ImGuizmo::SCALE;
    }
    return ImGuizmo::TRANSLATE;
}

} // namespace

void moveObjects(const std::vector<Object *> &objects, const Eigen::Isometry3f &motion) {
    const Eigen::Matrix3f rotation = Eigen::Quaternionf(motion.rotation()).normalized().toRotationMatrix();
    for (Object *object : roots(objects)) {
        object->setWorldFrame(motion * object->worldOrigin(), rotation * object->worldAxis());
    }
}

void scaleObjects(const std::vector<Object *> &objects, const Eigen::Vector3f &factors) {
    for (Object *object : roots(objects)) {
        object->setLocalScale(object->localScale().cwiseProduct(factors));
    }
}

void TransformGizmo::manipulate(Camera &camera, const std::vector<Object *> &selection,
                                const Eigen::AlignedBox2f &rect) const {
    if (selection.empty()) {
        return;
    }
    ImGuizmo::SetDrawlist();
    ImGuizmo::SetRect(rect.min().x(), rect.min().y(), rect.sizes().x(), rect.sizes().y());
    ImGuizmo::SetOrthographic(dynamic_cast<const OrthographicCamera *>(&camera) != nullptr);
    const Eigen::Matrix4f pivot = selection.back()->frame().getWorldTransform();
    Eigen::Matrix4f moved = pivot;
    const Eigen::Matrix4f view = camera.view();
    const Eigen::Matrix4f projection = camera.projection();
    // Scale handles always work in the pivot's own axes; translation and rotation in world axes.
    if (!ImGuizmo::Manipulate(view.data(), projection.data(), imguizmoOperation(operation_), ImGuizmo::WORLD,
                              moved.data())) {
        return;
    }
    if (operation_ == GizmoOperation::Scale) {
        scaleObjects(selection, moved.topLeftCorner<3, 3>().colwise().norm().transpose().cwiseQuotient(
                                    pivot.topLeftCorner<3, 3>().colwise().norm().transpose()));
    } else {
        moveObjects(selection, Eigen::Isometry3f(moved * pivot.inverse()));
    }
}

bool TransformGizmo::holdsMouse() { return ImGuizmo::IsOver(); }

} // namespace vernon

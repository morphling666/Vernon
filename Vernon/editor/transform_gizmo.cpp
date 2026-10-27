#include "editor/transform_gizmo.h"

#include "imgui.h"

#include "ImGuizmo.h"

#include <unordered_set>

namespace vernon {
namespace {

using Rigid = utils::RigidTransform<f64, 3>;
using VectorScale = utils::VectorScaleTransform<f64, 3>;

/// The entities that move on their own: each placed one of `entities` not placed, at any depth, in another of them.
std::vector<world::Entity> roots(const world::World &world, const std::vector<world::Entity> &entities) {
    const std::unordered_set<world::Entity> moving(entities.begin(), entities.end());
    std::vector<world::Entity> found;
    for (const world::Entity entity : entities) {
        if (!world.alive(entity) || !world.get<WorldFromLocal>(entity)) {
            continue;
        }
        bool carried = false;
        for (world::Entity parent = world.get<ParentFromLocal>(entity)->get().parent; parent.valid() && !carried;
             parent = world.get<ParentFromLocal>(parent)->get().parent) {
            carried = moving.count(parent) != 0;
        }
        if (!carried) {
            found.push_back(entity);
        }
    }
    return found;
}

/// `transform` with its local scale multiplied by `factors`; none when a factor is not positive.
Option<SpaceTransform> scaled(const SpaceTransform &transform, const Eigen::Vector3d &factors) {
    const auto rescaled = [](const auto &value, const Eigen::Vector3d &scale) -> Option<SpaceTransform> {
        auto made = VectorScale::from(value.rotation(), scale, value.translation());
        return made ? Option<SpaceTransform>(std::move(made).unwrap()) : none;
    };
    if (!(factors.minCoeff() > 0.0)) {
        return none;
    }
    if (const auto *rigid = std::get_if<Rigid>(&transform)) {
        return rescaled(*rigid, factors);
    }
    if (const auto *similarity = std::get_if<utils::SimilarityTransform<f64, 3>>(&transform)) {
        return rescaled(*similarity, similarity->scale() * factors);
    }
    if (const auto *vector_scale = std::get_if<VectorScale>(&transform)) {
        return rescaled(*vector_scale, vector_scale->scale().cwiseProduct(factors));
    }
    return utils::compose(transform, SpaceTransform(VectorScale::from({}, factors, Eigen::Vector3d::Zero()).unwrap()));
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

void moveEntities(world::World &world, const std::vector<world::Entity> &entities, const Rigid &motion) {
    for (const world::Entity entity : roots(world, entities)) {
        const ParentFromLocal current = world.get<ParentFromLocal>(entity)->get();
        const SpaceTransform world_from_parent =
            current.parent.valid()
                ? world.get<WorldFromLocal>(current.parent).expect("a placed entity's parent is placed").get().transform
                : SpaceTransform(Rigid{});
        const SpaceTransform moved = utils::compose(
            utils::inverse(world_from_parent),
            utils::compose(SpaceTransform(motion), utils::compose(world_from_parent, current.transform)));
        world.set(entity, ParentFromLocal{current.parent, moved}).expect("a placed entity takes a transform");
    }
}

void scaleEntities(world::World &world, const std::vector<world::Entity> &entities, const Eigen::Vector3d &factors) {
    for (const world::Entity entity : roots(world, entities)) {
        const ParentFromLocal current = world.get<ParentFromLocal>(entity)->get();
        if (Option<SpaceTransform> transform = scaled(current.transform, factors)) {
            world.set(entity, ParentFromLocal{current.parent, std::move(*transform)})
                .expect("a placed entity takes a transform");
        }
    }
}

void dragEntities(world::World &world, const std::vector<world::Entity> &entities, const GizmoDrag &drag) {
    if (const auto *motion = std::get_if<Rigid>(&drag.change)) {
        moveEntities(world, entities, *motion);
    } else {
        scaleEntities(world, entities, std::get<Eigen::Vector3d>(drag.change));
    }
}

Option<GizmoDrag> manipulateGizmo(GizmoOperation operation, const SpaceTransform &world_from_pivot,
                                  const render::FrameView &view, const geometry::AxisAlignedBound2f &rect) {
    // The view is camera-relative, so the handles are too: f32 then only holds offsets from the camera.
    Eigen::Matrix4d camera_from_pivot = utils::matrix(world_from_pivot);
    camera_from_pivot.block<3, 1>(0, 3) -= view.position;
    const Eigen::Matrix4f pivot = camera_from_pivot.cast<f32>();
    Eigen::Matrix4f moved = pivot;
    ImGuizmo::SetDrawlist();
    ImGuizmo::SetRect(rect.minVertex().x(), rect.minVertex().y(), rect.sizes().x(), rect.sizes().y());
    ImGuizmo::SetOrthographic(false);
    // Scale handles always work in the pivot's own axes; translation and rotation in world axes.
    if (!ImGuizmo::Manipulate(view.view.data(), view.projection.data(), imguizmoOperation(operation), ImGuizmo::WORLD,
                              moved.data())) {
        return none;
    }
    if (operation == GizmoOperation::Scale) {
        const Eigen::Vector3d factors = moved.topLeftCorner<3, 3>()
                                            .colwise()
                                            .norm()
                                            .transpose()
                                            .cwiseQuotient(pivot.topLeftCorner<3, 3>().colwise().norm().transpose())
                                            .cast<f64>();
        return GizmoDrag{factors};
    }
    const Eigen::Matrix4d delta = moved.cast<f64>() * pivot.cast<f64>().inverse();
    auto rotation = utils::Rotation<f64, 3>::nearest(delta.topLeftCorner<3, 3>());
    if (!rotation) {
        return none;
    }
    // A motion about the camera is the same rotation about the world origin, translated by what it does to the camera.
    const Eigen::Vector3d translation =
        delta.block<3, 1>(0, 3) + view.position - (rotation.unwrap().matrix() * view.position);
    auto motion = Rigid::from(std::move(rotation).unwrap(), translation);
    if (!motion) {
        return none;
    }
    return GizmoDrag{std::move(motion).unwrap()};
}

bool gizmoHoldsMouse() { return ImGuizmo::IsOver(); }

} // namespace vernon

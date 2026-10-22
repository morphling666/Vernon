#include "editor/editor_camera.h"

#include "scene/imported_scene.h"
#include "scene/world_render_bridge.h"

#include <algorithm>
#include <cmath>

namespace vernon {
namespace {

using Rigid = utils::RigidTransform<f64, 3>;
using Rotation = utils::Rotation<f64, 3>;

Rigid poseOf(const world::World &world, world::Entity camera) {
    return transformAs<Rigid>(world.get<ParentFromLocal>(camera).expect("an editor camera is placed").get().transform)
        .expect("an editor camera's pose is rigid")
        .get();
}

const CameraRig &rigOf(const world::World &world, world::Entity camera) {
    return world.get<CameraRig>(camera).expect("an editor camera has a rig").get();
}

void place(world::World &world, world::Entity camera, const Rotation &rotation, const Eigen::Vector3d &eye) {
    world.set(camera, ParentFromLocal{{}, Rigid::from(rotation, eye).expect("an editor camera stays finite")})
        .expect("an editor camera takes a pose");
}

/// The point of a virtual ball under pixel `pixel`, in camera axes: the ball fills the image, and a pixel off it maps
/// to its rim.
Eigen::Vector3d ballPoint(const Eigen::Vector2d &pixel, const std::array<f64, 2> &extent) {
    Eigen::Vector3d point(((2.0 * pixel.x()) - extent[0]) / extent[0], -((2.0 * pixel.y()) - extent[1]) / extent[1],
                          0.0);
    const f64 length2 = point.head<2>().squaredNorm();
    if (length2 <= 1.0) {
        point.z() = -std::sqrt(1.0 - length2);
    } else {
        point.normalize();
    }
    return point;
}

/// The camera-axes rotation taking the ball point under `from` to the one under `to`; none for no drag.
Option<Rotation> arcball(const Eigen::Vector2d &from, const Eigen::Vector2d &to, const std::array<f64, 2> &extent) {
    const Eigen::Vector3d start = ballPoint(from, extent);
    const Eigen::Vector3d end = ballPoint(to, extent);
    const Eigen::Vector3d axis = start.cross(end);
    if (axis.squaredNorm() <= 1.0e-12) {
        return none;
    }
    const f64 angle = std::acos(std::clamp(start.dot(end), -1.0, 1.0));
    return Rotation::nearest(Eigen::AngleAxisd(angle, axis.normalized()).toRotationMatrix()).expect("an axis rotation");
}

/// `rotation` turned about its view axis until its rows are level, perpendicular to `up`; as it is when it looks along
/// `up`.
Rotation level(const Rotation &rotation, const Eigen::Vector3d &up) {
    const Eigen::Matrix3d &axes = rotation.matrix();
    const Eigen::Vector3d right = up.cross(axes.col(2));
    if (right.norm() <= 1.0e-9) {
        return rotation;
    }
    // Signed to follow the turned rows, so that a turn over the pole goes on rather than flipping back.
    Eigen::Matrix3d levelled;
    levelled.col(0) = right.normalized() * (right.dot(axes.col(0)) < 0.0 ? -1.0 : 1.0);
    levelled.col(2) = axes.col(2);
    levelled.col(1) = levelled.col(2).cross(levelled.col(0));
    return Rotation::nearest(levelled).expect("level axes are a rotation");
}

} // namespace

Result<world::Entity, std::string> spawnEditorCamera(world::World &world, std::string name, const Eigen::Vector3d &eye,
                                                     const Eigen::Vector3d &focus, const Eigen::Vector3d &up,
                                                     CameraLens lens) {
    auto pose = cameraLookAt(eye, focus, up);
    if (!pose) {
        return Err(std::move(pose).unwrap_err());
    }
    const world::Entity camera = spawnPart(world, std::move(name), {}, std::move(pose).unwrap());
    world.set(camera, lens).expect("a new camera takes a lens");
    world.set(camera, CameraRig{(eye - focus).norm(), up.normalized()}).expect("a new camera takes a rig");
    return Ok(camera);
}

void flyCamera(world::World &world, world::Entity camera, const Eigen::Vector3d &offset) {
    const Rigid pose = poseOf(world, camera);
    place(world, camera, pose.rotation(), pose.translation() + (pose.rotation().matrix() * offset));
}

void turnCamera(world::World &world, world::Entity camera, const Eigen::Vector2d &from, const Eigen::Vector2d &to,
                const std::array<f64, 2> &extent) {
    const Option<Rotation> turn = arcball(from, to, extent);
    if (!turn) {
        return;
    }
    const Rigid pose = poseOf(world, camera);
    place(world, camera, level(pose.rotation() * *turn, rigOf(world, camera).up), pose.translation());
}

void orbitCamera(world::World &world, world::Entity camera, const Eigen::Vector2d &from, const Eigen::Vector2d &to,
                 const std::array<f64, 2> &extent) {
    const Option<Rotation> turn = arcball(from, to, extent);
    if (!turn) {
        return;
    }
    const Rigid pose = poseOf(world, camera);
    const CameraRig &rig = rigOf(world, camera);
    const Eigen::Vector3d focus = pose.translation() - (pose.rotation().matrix().col(2) * rig.focus_distance);
    const Rotation turned = level(pose.rotation() * *turn, rig.up);
    place(world, camera, turned, focus + (turned.matrix().col(2) * rig.focus_distance));
}

void dollyCamera(world::World &world, world::Entity camera, f64 distance) {
    CameraRig rig = rigOf(world, camera);
    if (!(distance < rig.focus_distance)) {
        return;
    }
    rig.focus_distance -= distance;
    flyCamera(world, camera, Eigen::Vector3d(0.0, 0.0, -distance));
    world.set(camera, rig).expect("an editor camera takes its rig");
}

} // namespace vernon

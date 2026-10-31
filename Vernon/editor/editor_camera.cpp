#include "editor/editor_camera.h"

#include "model/import/imported_scene.h"

#include <algorithm>
#include <cmath>

namespace vernon {
namespace {

using Rigid = utils::RigidTransform<f64, 3>;
using Rotation = utils::Rotation<f64, 3>;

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

Result<Unit, std::string> EditorCamera::accepts(const Access &access) {
    const ParentFromLocal &local = access.get<ParentFromLocal>();
    if (local.parent.valid() || !transformAs<Rigid>(local.transform)) {
        return Err(std::string("is not placed in world space by a rigid transform"));
    }
    return Ok(unit);
}

Result<EditorCamera, std::string> EditorCamera::spawn(world::World &world, std::string name, const Eigen::Vector3d &eye,
                                                      const Eigen::Vector3d &focus, const Eigen::Vector3d &up,
                                                      CameraLens lens) {
    auto pose = Camera::lookAt(eye, focus, up);
    if (!pose) {
        return Err(std::move(pose).unwrap_err());
    }
    const world::Entity camera = spawnPart(world, std::move(name), {}, std::move(pose).unwrap());
    world.set(camera, lens).expect("a new camera takes a lens");
    world.set(camera, CameraRig{(eye - focus).norm(), up.normalized()}).expect("a new camera takes a rig");
    return cast(world, camera);
}

const Rigid &EditorCamera::pose() const {
    return transformAs<Rigid>(get<ParentFromLocal>().transform).expect("an editor camera's pose is rigid").get();
}

void EditorCamera::place(const Rotation &rotation, const Eigen::Vector3d &eye) const {
    world()
        .set(entity(), ParentFromLocal{{}, Rigid::from(rotation, eye).expect("an editor camera stays finite")})
        .expect("an editor camera takes a pose");
}

Result<Unit, std::string> EditorCamera::look(const Eigen::Vector3d &eye, const Eigen::Vector3d &focus) const {
    auto looking = Camera::lookAt(eye, focus, rig().up);
    if (!looking) {
        return Err(std::move(looking).unwrap_err());
    }
    place(looking.unwrap().rotation(), eye);
    CameraRig rig = this->rig();
    rig.focus_distance = (eye - focus).norm();
    world().set(entity(), rig).expect("an editor camera takes a rig");
    return Ok(unit);
}

void EditorCamera::fly(const Eigen::Vector3d &offset) const {
    const Rigid moved = pose();
    place(moved.rotation(), moved.translation() + (moved.rotation().matrix() * offset));
}

void EditorCamera::shift(const Eigen::Vector3d &offset) const {
    const Rigid moved = pose();
    place(moved.rotation(), moved.translation() + offset);
}

void EditorCamera::turn(const Eigen::Vector2d &from, const Eigen::Vector2d &to,
                        const std::array<f64, 2> &extent) const {
    const Option<Rotation> turned = arcball(from, to, extent);
    if (!turned) {
        return;
    }
    const Rigid moved = pose();
    place(level(moved.rotation() * *turned, rig().up), moved.translation());
}

void EditorCamera::orbit(const Eigen::Vector2d &from, const Eigen::Vector2d &to,
                         const std::array<f64, 2> &extent) const {
    const Option<Rotation> turned = arcball(from, to, extent);
    if (!turned) {
        return;
    }
    const Rigid moved = pose();
    const CameraRig &held = rig();
    const Eigen::Vector3d focus = moved.translation() - (moved.rotation().matrix().col(2) * held.focus_distance);
    const Rotation levelled = level(moved.rotation() * *turned, held.up);
    place(levelled, focus + (levelled.matrix().col(2) * held.focus_distance));
}

void EditorCamera::circle(f64 angle) const {
    const Rigid moved = pose();
    const CameraRig &held = rig();
    const Eigen::Vector3d focus = moved.translation() - (moved.rotation().matrix().col(2) * held.focus_distance);
    const Eigen::Matrix3d turn = Eigen::AngleAxisd(angle, held.up).toRotationMatrix();
    place(Rotation::nearest(turn * moved.rotation().matrix()).expect("a turned rotation"),
          focus + (turn * (moved.translation() - focus)));
}

void EditorCamera::dolly(f64 distance) const {
    if (!(distance < rig().focus_distance)) {
        return;
    }
    fly(Eigen::Vector3d(0.0, 0.0, -distance));
    write<CameraRig>().focus_distance -= distance;
}

} // namespace vernon

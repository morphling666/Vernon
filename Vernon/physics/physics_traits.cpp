#include "physics_traits.h"

#include "geometry/collision/convex_core.hpp"

#include <Eigen/Cholesky>

namespace vernon {
namespace physics {
namespace {

template <typename Access> Result<Unit, std::string> oneKind(const Access &access) {
    const int kinds = int(access.template has<RigidMotion>()) + int(access.template has<PointMotion>()) +
                      int(access.template has<Articulation>());
    if (kinds > 1) {
        return Err(std::string("is more than one of a rigid body, a particle and an articulation"));
    }
    return Ok(unit);
}

} // namespace

bool movable(const ColliderShape &shape) {
    return std::visit(
        [](const auto &held) {
            using Shape = std::decay_t<decltype(held)>;
            return geometry::is_convex_shape<Shape> || std::is_same_v<Shape, geometry::SdfShape>;
        },
        shape);
}

Option<world::Entity> colliderBody(BodyLookup world, world::Entity collider) {
    world::Entity entity = collider;
    // Not `Body::cast`: the walk runs per collider per step, and a rejection builds a message.
    while (!world.admits<Body>(entity)) {
        const auto local = world.get<ParentFromLocal>(entity);
        if (!local || !world.alive(local->get().parent)) {
            return none;
        }
        entity = local->get().parent;
    }
    return entity;
}

Result<Unit, std::string> FreeBody::accepts(const Access &access) {
    if (auto one = oneKind(access); one.is_err()) {
        return one;
    }
    if (access.has<Articulation>()) {
        return Err(std::string("is an articulation"));
    }
    const BodyInertia &inertia = access.get<BodyInertia>();
    if (!(inertia.mass > 0.0)) {
        return Err(std::string("has a mass that is not positive"));
    }
    if (access.has<RigidMotion>() && (!inertia.rotational.isApprox(inertia.rotational.transpose()) ||
                                      inertia.rotational.llt().info() != Eigen::Success)) {
        return Err(std::string("is a rigid body whose rotational inertia is not positive definite"));
    }
    // A parent's destruction clears `parent` (`RelationPolicy::Detach`), so a valid one is alive.
    const ParentFromLocal &local = access.get<ParentFromLocal>();
    if (local.parent.valid()) {
        return Err(std::string("is not placed in world space"));
    }
    if (!transformAs<ColliderPose>(local.transform)) {
        return Err(std::string("is not placed by a rigid transform"));
    }
    return Ok(unit);
}

const ColliderPose &FreeBody::worldFromBody() const {
    return transformAs<ColliderPose>(get<ParentFromLocal>().transform)
        .expect("a free body is placed by a rigid transform")
        .get();
}

Result<Unit, std::string> ArticulationRoot::accepts(const Access &access) {
    if (auto one = oneKind(access); one.is_err()) {
        return one;
    }
    const Articulation &state = access.get<Articulation>();
    if (!state.model) {
        return Err(std::string("is an articulation without a model"));
    }
    const kinematics::KinematicGraph &graph = state.model->kinematicGraph();
    if (static_cast<int>(state.links.size()) != graph.boneCount() || state.q.size() != graph.configLength() ||
        state.v.size() != graph.degreeOfFreedom() || state.tau.size() != graph.degreeOfFreedom()) {
        return Err(std::string("is an articulation that does not match its model"));
    }
    const auto world_from_root = transformAs<ColliderPose>(access.get<WorldFromLocal>().transform);
    if (!world_from_root) {
        return Err(std::string("is not placed by a rigid transform"));
    }
    if ((world_from_root->get().linear().col(2) - Eigen::Vector3d::UnitZ()).norm() > 1e-9) {
        return Err(std::string("does not keep +z up"));
    }
    return Ok(unit);
}

const ColliderPose &ArticulationRoot::worldFromRoot() const {
    return transformAs<ColliderPose>(get<WorldFromLocal>().transform)
        .expect("an articulation root is placed by a rigid transform")
        .get();
}

Result<ColliderPose, std::string> PlacedCollider::worldFromCollider() const {
    const auto pose = transformAs<ColliderPose>(get<WorldFromLocal>().transform);
    if (!pose) {
        return Err("collider " + world::describe(entity()) + " is not placed by a rigid transform");
    }
    return Ok(pose->get());
}

} // namespace physics
} // namespace vernon

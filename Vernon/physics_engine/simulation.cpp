#include "simulation.h"
#include "articulation.h"
#include "constraint.h"
#include "geometry/common/common.hpp"
#include "multibody.h"
#include "scene/transform_hierarchy.h"
#include "utils/utils.h"

#include <algorithm>
#include <numeric>
#include <unordered_map>

namespace vernon {
namespace physics {
namespace {

using Rotation = utils::Rotation<f64, 3>;

const Eigen::Vector3d gravity{0.0, 0.0, -gravity_acc};

/// An articulation's model and the terms of its equations of motion at the step's starting configuration, where they
/// stay: its velocities are expressed in its joints' frames at that configuration.
struct ArticulatedTerms {
    std::shared_ptr<const kinematics::Skeleton> model;
    ColliderPose world_from_root;
    std::unordered_map<world::Entity, int> bone_of;
    Eigen::MatrixXd mass;
    Eigen::VectorXd bias;
    std::vector<ColliderPose> world_from_links;
    /// Maps the velocity to each link's, as angular then linear at the link's origin, along the link's axes.
    std::vector<Eigen::MatrixXd> link_jacobians;
};

enum class BodyKind { Rigid, Point, Articulated };

/// A body's slice of its cluster's state. A rigid body's configuration is its orientation quaternion as (w, x, y, z),
/// then the position of its center of mass; its velocity is angular, then that of its center of mass, both along world
/// axes. A particle's are the position and velocity of its center of mass. An articulation's are as in its model.
struct Body {
    world::Entity entity;
    BodyKind kind{BodyKind::Rigid};
    BodyInertia inertia;
    /// The orientation a particle keeps.
    Rotation orientation;
    std::shared_ptr<const ArticulatedTerms> articulated;
    int config_start{0};
    int velocity_start{0};

    int configSize() const {
        switch (kind) {
        case BodyKind::Rigid:
            return 7;
        case BodyKind::Point:
            return 3;
        case BodyKind::Articulated:
            break;
        }
        return articulated->model->configLength();
    }
    int velocitySize() const {
        switch (kind) {
        case BodyKind::Rigid:
            return 6;
        case BodyKind::Point:
            return 3;
        case BodyKind::Articulated:
            break;
        }
        return articulated->model->degreeOfFreedom();
    }
    int positionStart() const { return config_start + (kind == BodyKind::Rigid ? 4 : 0); }
    int linearVelocityStart() const { return velocity_start + (kind == BodyKind::Rigid ? 3 : 0); }
};

Eigen::Matrix3d orientationOf(const Body &body, const Eigen::VectorXd &q) {
    if (body.kind == BodyKind::Point) {
        return body.orientation.matrix();
    }
    const auto c = q.segment<4>(body.config_start);
    return Eigen::Quaterniond(c(0), c(1), c(2), c(3)).normalized().toRotationMatrix();
}

Eigen::Vector3d centerOf(const Body &body, const Eigen::VectorXd &q) { return q.segment<3>(body.positionStart()); }

/// The world pose of a rigid body's or particle's frame, or of an articulation's link `bone`.
ColliderPose poseOf(const Body &body, const Eigen::VectorXd &q, int bone = 0) {
    if (body.kind == BodyKind::Articulated) {
        const ArticulatedTerms &terms = *body.articulated;
        return terms.world_from_root *
               terms.model->kinematicGraph().basePoses(q.segment(body.config_start, body.configSize()))[bone];
    }
    const Eigen::Matrix3d orientation = orientationOf(body, q);
    const Rotation rotation = Rotation::nearest(orientation).expect("a unit quaternion is a rotation");
    return ColliderPose::from(rotation, centerOf(body, q) - orientation * body.inertia.center)
        .expect("a body's position stays finite");
}

Eigen::MatrixXd massBlock(const Body &body, const Eigen::VectorXd &q) {
    if (body.kind == BodyKind::Articulated) {
        return body.articulated->mass;
    }
    Eigen::MatrixXd block = Eigen::MatrixXd::Identity(body.velocitySize(), body.velocitySize()) * body.inertia.mass;
    if (body.kind == BodyKind::Rigid) {
        const Eigen::Matrix3d world_from_body = orientationOf(body, q);
        block.topLeftCorner<3, 3>() = world_from_body * body.inertia.rotational * world_from_body.transpose();
    }
    return block;
}

/// The gyroscopic, Coriolis and gravity terms of the equations of motion, which the applied force works against.
Eigen::VectorXd biasForce(const Body &body, const Eigen::VectorXd &q, const Eigen::VectorXd &v) {
    if (body.kind == BodyKind::Articulated) {
        return body.articulated->bias;
    }
    Eigen::VectorXd bias(body.velocitySize());
    bias.tail<3>() = -body.inertia.mass * gravity;
    if (body.kind == BodyKind::Rigid) {
        const Eigen::Matrix3d world_from_body = orientationOf(body, q);
        const Eigen::Vector3d angular = v.segment<3>(body.velocity_start);
        bias.head<3>() =
            angular.cross(world_from_body * body.inertia.rotational * world_from_body.transpose() * angular);
    }
    return bias;
}

/// Maps the body's velocity to that of the world point `point` moving with it, or with its link `bone`.
Eigen::MatrixXd pointJacobian(const Body &body, const Eigen::VectorXd &q, int bone, const Eigen::Vector3d &point) {
    switch (body.kind) {
    case BodyKind::Point:
        return Eigen::Matrix3d::Identity();
    case BodyKind::Rigid: {
        Eigen::MatrixXd jacobian(3, 6);
        jacobian.leftCols<3>() = -utils::euclideanCross<f64>(point - centerOf(body, q));
        jacobian.rightCols<3>().setIdentity();
        return jacobian;
    }
    case BodyKind::Articulated:
        break;
    }
    const ArticulatedTerms &terms = *body.articulated;
    const ColliderPose &world_from_link = terms.world_from_links[bone];
    const Eigen::Matrix3d world_from_axes = world_from_link.linear();
    const Eigen::Vector3d arm = world_from_axes.transpose() * (point - world_from_link.translation());
    Eigen::Matrix<f64, 3, 6> link_to_point;
    link_to_point << -utils::euclideanCross<f64>(arm), Eigen::Matrix3d::Identity();
    return world_from_axes * link_to_point * terms.link_jacobians[bone];
}

/// Writes into `next_q` and `next_v` the configuration and velocity `time_step` after `q`, where the velocity `v0`
/// becomes `v`. Only an articulation's velocity changes, re-expressed in its joints' moved frames.
void integrate(const Body &body, const Eigen::VectorXd &q, const Eigen::VectorXd &v0, const Eigen::VectorXd &v,
               f64 time_step, Eigen::VectorXd &next_q, Eigen::VectorXd &next_v) {
    if (body.kind == BodyKind::Articulated) {
        const auto velocity = [&](const Eigen::VectorXd &all) {
            return all.segment(body.velocity_start, body.velocitySize());
        };
        auto [velocity_after, config_after] = body.articulated->model->kinematicGraph().integration(
            q.segment(body.config_start, body.configSize()), velocity(v0), velocity(v) - velocity(v0), time_step);
        next_q.segment(body.config_start, body.configSize()) = config_after;
        next_v.segment(body.velocity_start, body.velocitySize()) = velocity_after;
        return;
    }
    next_q.segment<3>(body.positionStart()) =
        q.segment<3>(body.positionStart()) + time_step * v.segment<3>(body.linearVelocityStart());
    if (body.kind == BodyKind::Rigid) {
        const auto c = q.segment<4>(body.config_start);
        const Eigen::Quaterniond orientation(c(0), c(1), c(2), c(3));
        const Eigen::Vector3d angular = v.segment<3>(body.velocity_start);
        const Eigen::Quaterniond spin = Eigen::Quaterniond(0.0, angular.x(), angular.y(), angular.z()) * orientation;
        Eigen::Quaterniond next(Eigen::Vector4d(orientation.coeffs() + 0.5 * time_step * spin.coeffs()));
        next.normalize();
        next_q.segment<4>(body.config_start) << next.w(), next.x(), next.y(), next.z();
    }
    next_v.segment(body.velocity_start, body.velocitySize()) = v.segment(body.velocity_start, body.velocitySize());
}

/// One collider of a contact. With a body, `placement` is the collider relative to the body's frame, or to its link
/// `bone` on an articulation; without one, it is the collider in world space.
struct ContactSide {
    Option<usize> body;
    int bone{0};
    const Collider *collider{nullptr};
    ColliderPose placement;
};

/// A contact held at the normal and friction directions it was found with while the solver moves the bodies.
struct ContactConstraint {
    ContactSide a;
    ContactSide b;
    /// From `b` to `a`.
    Eigen::Vector3d normal;
    Eigen::Vector3d tangent;
    Eigen::Vector3d bitangent;
    f64 friction{0.0};
};

/// Bodies that contacts join, and those contacts; `bodies` indexes the step's bodies.
struct Cluster {
    std::vector<usize> bodies;
    std::vector<ContactConstraint> contacts;
};

ContactMaterial::CombineMode combinedMode(const ContactMaterial &a, const ContactMaterial &b) {
    return std::max(a.friction_combine, b.friction_combine);
}

f64 combinedFriction(const ContactMaterial &a, const ContactMaterial &b) {
    switch (combinedMode(a, b)) {
    case ContactMaterial::Min:
        return std::min(a.dynamic_friction, b.dynamic_friction);
    case ContactMaterial::Max:
        return std::max(a.dynamic_friction, b.dynamic_friction);
    case ContactMaterial::Multiply:
        return a.dynamic_friction * b.dynamic_friction;
    case ContactMaterial::Average:
        break;
    }
    return 0.5 * (a.dynamic_friction + b.dynamic_friction);
}

class Step {
public:
    Step(world::World &world, f64 time_step) : world_(world), time_step_(time_step) {}

    Result<Unit, std::string> run(const std::vector<ColliderContact> &contacts) {
        if (auto loaded = loadBodies(); loaded.is_err()) {
            return loaded;
        }
        std::vector<ContactConstraint> constraints;
        for (const ColliderContact &contact : contacts) {
            auto constraint = makeConstraint(contact);
            if (constraint.is_err()) {
                return Err(std::move(constraint).unwrap_err());
            }
            constraints.push_back(std::move(constraint).unwrap());
        }
        for (Cluster &cluster : clusters(std::move(constraints))) {
            solve(cluster);
        }
        return store();
    }

private:
    Result<Unit, std::string> loadBodies() {
        Option<std::string> error;
        std::vector<std::pair<world::Entity, BodyKind>> found;
        world_.each<RigidMotion>(
            [&](world::Entity entity, const RigidMotion &) { found.emplace_back(entity, BodyKind::Rigid); });
        world_.each<PointMotion>(
            [&](world::Entity entity, const PointMotion &) { found.emplace_back(entity, BodyKind::Point); });
        world_.each<Articulation>(
            [&](world::Entity entity, const Articulation &) { found.emplace_back(entity, BodyKind::Articulated); });
        for (const auto &[entity, kind] : found) {
            const int kinds = int(world_.has<RigidMotion>(entity)) + int(world_.has<PointMotion>(entity)) +
                              int(world_.has<Articulation>(entity));
            if (kinds > 1) {
                return Err("body " + world::describe(entity) +
                           " is more than one of a rigid body, a particle and an articulation");
            }
            auto body = kind == BodyKind::Articulated ? loadArticulation(entity) : loadBody(entity, kind);
            if (body.is_err()) {
                return Err(std::move(body).unwrap_err());
            }
            index_.emplace(entity, bodies_.size());
            bodies_.push_back(std::move(body).unwrap());
        }
        return Ok(unit);
    }

    /// Appends a body's state of `config_size` and `velocity_size` entries, uninitialized.
    void reserve(Body &body, int config_size, int velocity_size) {
        body.config_start = static_cast<int>(q_.size());
        body.velocity_start = static_cast<int>(v_.size());
        q_.conservativeResize(q_.size() + config_size);
        v_.conservativeResize(v_.size() + velocity_size);
        force_.conservativeResize(force_.size() + velocity_size);
    }

    Result<Body, std::string> loadArticulation(world::Entity root) {
        const std::string articulation = "articulation " + world::describe(root);
        const Articulation &state = world_.get<Articulation>(root)->get();
        if (!state.model) {
            return Err(articulation + " has no model");
        }
        const kinematics::KinematicGraph &graph = state.model->kinematicGraph();
        if (static_cast<int>(state.links.size()) != graph.boneCount() || state.q.size() != graph.configLength() ||
            state.v.size() != graph.degreeOfFreedom() || state.tau.size() != graph.degreeOfFreedom()) {
            return Err(articulation + " does not match its model");
        }
        const auto world_from_local = world_.get<WorldFromLocal>(root);
        const auto world_from_root =
            world_from_local ? transformAs<ColliderPose>(world_from_local->get().transform) : none;
        if (!world_from_root) {
            return Err(articulation + " is not placed by a rigid transform");
        }
        if ((world_from_root->get().linear().col(2) - Eigen::Vector3d::UnitZ()).norm() > 1e-9) {
            return Err(articulation + " does not keep +z up");
        }

        auto terms = std::make_shared<ArticulatedTerms>();
        terms->model = state.model;
        terms->world_from_root = world_from_root->get();
        const std::vector<kinematics::JointPose> root_from_links = graph.basePoses(state.q);
        for (int bone = 0; bone < graph.boneCount(); ++bone) {
            terms->bone_of.emplace(state.links[bone], bone);
            terms->world_from_links.push_back(terms->world_from_root * root_from_links[bone]);
        }
        const MultibodyMinimalCoordinates<f64> dynamics(state.model.get());
        IKResult<f64> kinematics =
            dynamics.inverseKinematics(Eigen::VectorXd::Zero(graph.degreeOfFreedom()), state.v, state.q);
        terms->mass = dynamics.calcInertiaTerm(kinematics.X, kinematics.joint_param, state.q);
        terms->bias = std::move(kinematics.tau);
        terms->link_jacobians = std::move(kinematics.Jacobi);

        Body body{root, BodyKind::Articulated};
        body.articulated = std::move(terms);
        reserve(body, body.configSize(), body.velocitySize());
        q_.segment(body.config_start, body.configSize()) = state.q;
        v_.segment(body.velocity_start, body.velocitySize()) = state.v;
        force_.segment(body.velocity_start, body.velocitySize()) = state.tau;
        return Ok(std::move(body));
    }

    Result<Body, std::string> loadBody(world::Entity entity, BodyKind kind) {
        const auto inertia = world_.get<BodyInertia>(entity);
        if (!inertia) {
            return Err("body " + world::describe(entity) + " has no inertia");
        }
        if (!(inertia->get().mass > 0.0)) {
            return Err("body " + world::describe(entity) + " has a mass that is not positive");
        }
        const auto local = world_.get<ParentFromLocal>(entity);
        if (!local || world_.alive(local->get().parent)) {
            return Err("body " + world::describe(entity) + " is not placed in world space");
        }
        const auto pose = transformAs<ColliderPose>(local->get().transform);
        if (!pose) {
            return Err("body " + world::describe(entity) + " is not placed by a rigid transform");
        }

        Body body{entity, kind, inertia->get(), pose->get().rotation()};
        reserve(body, body.configSize(), body.velocitySize());
        q_.segment<3>(body.positionStart()) = pose->get().mapPoint(body.inertia.center);
        if (kind == BodyKind::Rigid) {
            const Eigen::Quaterniond orientation(pose->get().linear());
            q_.segment<4>(body.config_start) << orientation.w(), orientation.x(), orientation.y(), orientation.z();
            const RigidMotion &motion = world_.get<RigidMotion>(entity)->get();
            v_.segment<6>(body.velocity_start) << motion.angular_velocity, motion.linear_velocity;
            force_.segment<6>(body.velocity_start) << motion.torque, motion.force;
        } else {
            const PointMotion &motion = world_.get<PointMotion>(entity)->get();
            v_.segment<3>(body.velocity_start) = motion.velocity;
            force_.segment<3>(body.velocity_start) = motion.force;
        }
        return Ok(std::move(body));
    }

    Result<ContactSide, std::string> makeSide(world::Entity collider, const Option<world::Entity> &body) {
        const auto shape = world_.get<Collider>(collider);
        const auto world_from_local = world_.get<WorldFromLocal>(collider);
        if (!shape || !world_from_local) {
            return Err("contact collider " + world::describe(collider) + " is not a placed collider");
        }
        const auto world_from_collider = transformAs<ColliderPose>(world_from_local->get().transform);
        if (!world_from_collider) {
            return Err("collider " + world::describe(collider) + " is not placed by a rigid transform");
        }
        if (!body) {
            return Ok(ContactSide{none, 0, &shape->get(), world_from_collider->get()});
        }
        const auto found = index_.find(*body);
        if (found == index_.end()) {
            return Err("contact body " + world::describe(*body) + " is not a body");
        }
        const Body &moving = bodies_[found->second];
        int bone = 0;
        if (moving.kind == BodyKind::Articulated) {
            auto link = linkOf(moving, collider);
            if (!link) {
                return Err("collider " + world::describe(collider) + " sits on no link of " + world::describe(*body));
            }
            bone = *link;
        }
        const ColliderPose world_from_body = poseOf(moving, q_, bone);
        return Ok(
            ContactSide{found->second, bone, &shape->get(), world_from_body.inverse() * world_from_collider->get()});
    }

    /// The link of an articulation that `collider` moves with: its nearest spatial ancestor, itself included, among the
    /// links.
    Option<int> linkOf(const Body &articulation, world::Entity collider) const {
        const auto &bone_of = articulation.articulated->bone_of;
        for (world::Entity entity = collider; world_.alive(entity);) {
            if (const auto found = bone_of.find(entity); found != bone_of.end()) {
                return found->second;
            }
            const auto local = world_.get<ParentFromLocal>(entity);
            if (!local) {
                break;
            }
            entity = local->get().parent;
        }
        return none;
    }

    Result<ContactConstraint, std::string> makeConstraint(const ColliderContact &contact) {
        const std::string pair =
            "colliders " + world::describe(contact.collider_a) + " and " + world::describe(contact.collider_b);
        if (!contact.result.contact) {
            return Err(pair + " do not touch");
        }
        if (!contact.body_a && !contact.body_b) {
            return Err(pair + " are both static");
        }
        auto a = makeSide(contact.collider_a, contact.body_a);
        if (a.is_err()) {
            return Err(std::move(a).unwrap_err());
        }
        auto b = makeSide(contact.collider_b, contact.body_b);
        if (b.is_err()) {
            return Err(std::move(b).unwrap_err());
        }
        ContactConstraint constraint{std::move(a).unwrap(), std::move(b).unwrap()};
        constraint.normal = contact.result.contact->normal.cast<f64>().normalized();
        const auto [tangent, bitangent] = geometry::getOrthogonalVectors<f64, 3>(constraint.normal);
        constraint.tangent = tangent;
        constraint.bitangent = bitangent;
        constraint.friction = combinedFriction(constraint.a.collider->material, constraint.b.collider->material);
        return Ok(std::move(constraint));
    }

    /// Groups the bodies the contacts join; a body no contact touches is a cluster of its own.
    std::vector<Cluster> clusters(std::vector<ContactConstraint> constraints) const {
        std::vector<usize> root(bodies_.size());
        std::iota(root.begin(), root.end(), usize{0});
        const auto find = [&](usize body) {
            while (root[body] != body) {
                body = root[body] = root[root[body]];
            }
            return body;
        };
        for (const ContactConstraint &constraint : constraints) {
            if (constraint.a.body && constraint.b.body) {
                root[find(*constraint.a.body)] = find(*constraint.b.body);
            }
        }
        std::vector<Cluster> result;
        std::unordered_map<usize, usize> cluster_of;
        for (usize body = 0; body < bodies_.size(); ++body) {
            const auto [found, added] = cluster_of.emplace(find(body), result.size());
            if (added) {
                result.emplace_back();
            }
            result[found->second].bodies.push_back(body);
        }
        for (ContactConstraint &constraint : constraints) {
            const usize body = constraint.a.body ? *constraint.a.body : *constraint.b.body;
            result[cluster_of.at(find(body))].contacts.push_back(std::move(constraint));
        }
        return result;
    }

    /// A cluster's bodies with their state gathered into vectors of its own. `sources[i]` is the step's index of
    /// `bodies[i]`, and `local` maps it back.
    struct ClusterState {
        std::vector<Body> bodies;
        std::vector<usize> sources;
        Eigen::VectorXd q;
        Eigen::VectorXd v;
        Eigen::VectorXd force;
        std::unordered_map<usize, usize> local;
    };

    ClusterState gather(const Cluster &cluster) const {
        ClusterState state;
        int config_length = 0;
        int dof = 0;
        for (const usize source : cluster.bodies) {
            Body body = bodies_[source];
            state.local.emplace(source, state.bodies.size());
            state.sources.push_back(source);
            body.config_start = config_length;
            body.velocity_start = dof;
            config_length += body.configSize();
            dof += body.velocitySize();
            state.bodies.push_back(std::move(body));
        }
        state.q.resize(config_length);
        state.v.resize(dof);
        state.force.resize(dof);
        for (usize i = 0; i < state.bodies.size(); ++i) {
            const Body &from = bodies_[state.sources[i]];
            const Body &to = state.bodies[i];
            state.q.segment(to.config_start, to.configSize()) = q_.segment(from.config_start, from.configSize());
            state.v.segment(to.velocity_start, to.velocitySize()) =
                v_.segment(from.velocity_start, from.velocitySize());
            state.force.segment(to.velocity_start, to.velocitySize()) =
                force_.segment(from.velocity_start, from.velocitySize());
        }
        return state;
    }

    void scatter(const ClusterState &state, const Eigen::VectorXd &q, const Eigen::VectorXd &v) {
        for (usize i = 0; i < state.bodies.size(); ++i) {
            const Body &from = state.bodies[i];
            const Body &to = bodies_[state.sources[i]];
            q_.segment(to.config_start, to.configSize()) = q.segment(from.config_start, from.configSize());
            v_.segment(to.velocity_start, to.velocitySize()) = v.segment(from.velocity_start, from.velocitySize());
        }
    }

    static Eigen::MatrixXd massMatrix(const ClusterState &state, const Eigen::VectorXd &q) {
        Eigen::MatrixXd mass = Eigen::MatrixXd::Zero(state.v.size(), state.v.size());
        for (const Body &body : state.bodies) {
            mass.block(body.velocity_start, body.velocity_start, body.velocitySize(), body.velocitySize()) =
                massBlock(body, q);
        }
        return mass;
    }

    static Eigen::VectorXd bias(const ClusterState &state, const Eigen::VectorXd &q, const Eigen::VectorXd &v) {
        Eigen::VectorXd result(state.v.size());
        for (const Body &body : state.bodies) {
            result.segment(body.velocity_start, body.velocitySize()) = biasForce(body, q, v);
        }
        return result;
    }

    /// The configuration and velocity a step after the cluster's start, where its velocity becomes `v`.
    std::pair<Eigen::VectorXd, Eigen::VectorXd> integrated(const ClusterState &state, const Eigen::VectorXd &v) const {
        Eigen::VectorXd next_q = state.q;
        Eigen::VectorXd next_v = v;
        for (const Body &body : state.bodies) {
            integrate(body, state.q, state.v, v, time_step_, next_q, next_v);
        }
        return {std::move(next_q), std::move(next_v)};
    }

    struct ContactRows {
        f64 distance{0.0};
        Eigen::RowVectorXd normal;
        Eigen::MatrixXd friction;
    };

    /// The contact's signed distance and its normal and friction rows at configuration `q`.
    static ContactRows evaluate(const ClusterState &state, const Eigen::VectorXd &q, const ContactConstraint &contact) {
        const auto world_from_collider = [&](const ContactSide &side) {
            return side.body ? poseOf(state.bodies[state.local.at(*side.body)], q, side.bone) * side.placement
                             : side.placement;
        };
        const geometry::CollisionResult3f result =
            collide(placeShape(*contact.a.collider, world_from_collider(contact.a)),
                    placeShape(*contact.b.collider, world_from_collider(contact.b)));
        Eigen::Matrix3d directions;
        directions << contact.normal.transpose(), contact.tangent.transpose(), contact.bitangent.transpose();
        Eigen::MatrixXd rows = Eigen::MatrixXd::Zero(3, state.v.size());
        const auto add = [&](const ContactSide &side, const Eigen::Vector3f &witness, f64 sign) {
            if (!side.body) {
                return;
            }
            const Body &body = state.bodies[state.local.at(*side.body)];
            rows.middleCols(body.velocity_start, body.velocitySize()) +=
                sign * directions * pointJacobian(body, q, side.bone, witness.cast<f64>());
        };
        add(contact.a, result.witness_a, 1.0);
        add(contact.b, result.witness_b, -1.0);
        return {static_cast<f64>(result.distance), rows.row(0), rows.bottomRows(2)};
    }

    /// The next configuration and velocity under the cluster's contacts, by non-smooth Newton iterations on the
    /// Fischer-Burmeister form of the contact and friction complementarity conditions.
    std::pair<Eigen::VectorXd, Eigen::VectorXd> solveContacts(const ClusterState &state,
                                                              const std::vector<ContactConstraint> &contacts) const {
        constexpr f64 step_length = 0.25;
        constexpr f64 regularization = 1e-6;
        constexpr f64 tolerance = 1e-2;
        constexpr f64 friction_threshold = 1e-10;
        constexpr int max_iterations = 200;
        const f64 h = time_step_;
        const int dof = static_cast<int>(state.v.size());
        const int n = static_cast<int>(contacts.size());
        const int rows = 3 * n;

        Eigen::VectorXd friction(n);
        for (int j = 0; j < n; ++j) {
            friction(j) = contacts[j].friction;
        }
        Eigen::VectorXd lambda = Eigen::VectorXd::Zero(rows);
        Eigen::VectorXd v = Eigen::VectorXd::Zero(dof);
        Eigen::VectorXd q = state.q;
        Eigen::VectorXd bias_velocity = state.v;
        for (int i = 0;; ++i) {
            const Eigen::MatrixXd mass = massMatrix(state, q);
            const Eigen::MatrixXd mass_inverse = mass.inverse();
            Eigen::VectorXd distance(n);
            Eigen::MatrixXd normal_rows(n, dof);
            Eigen::MatrixXd friction_rows(2 * n, dof);
            for (int j = 0; j < n; ++j) {
                ContactRows contact = evaluate(state, q, contacts[j]);
                distance(j) = contact.distance;
                normal_rows.row(j) = contact.normal;
                friction_rows.middleRows(2 * j, 2) = contact.friction;
            }
            const Eigen::VectorXd lambda_n = lambda.head(n);
            const Eigen::VectorXd lambda_f = lambda.tail(2 * n);
            const Eigen::MatrixXd normal_effective = normal_rows * mass_inverse * normal_rows.transpose();
            const Eigen::MatrixXd friction_effective = friction_rows * mass_inverse * friction_rows.transpose();
            const Eigen::VectorXd normal_r = h * h * normal_effective.diagonal();
            const Eigen::VectorXd friction_r = h * friction_effective.diagonal();
            const Eigen::VectorXd w =
                FischerBurmeister::evalfrictionW(friction_rows * v, lambda_f, friction, lambda_n, friction_r);
            // A contact that can bear no friction force has its friction rows reduced to lambda_f = 0: they neither
            // see nor push the velocity. Keeping them coupled would make the contact stick.
            Eigen::MatrixXd sliding = Eigen::MatrixXd::Identity(2 * n, 2 * n);
            for (int j = 0; j < n; ++j) {
                if (friction(j) * lambda_n(j) > friction_threshold) {
                    sliding.block<2, 2>(2 * j, 2 * j) = Eigen::Matrix2d::Identity() * w(j);
                } else {
                    friction_rows.middleRows(2 * j, 2).setZero();
                }
            }

            Eigen::MatrixXd jacobian(rows, dof);
            jacobian.topRows(n) = FischerBurmeister::contactPartialQ(distance, lambda_n, normal_rows, normal_r);
            jacobian.bottomRows(2 * n) = friction_rows;
            Eigen::MatrixXd compliance = Eigen::MatrixXd::Zero(rows, rows);
            compliance.topLeftCorner(n, n).diagonal() =
                FischerBurmeister::contactPartialLambda(distance, lambda_n, normal_r) / (h * h);
            compliance.bottomRightCorner(2 * n, 2 * n) = sliding / h;
            Eigen::VectorXd residual(rows);
            residual.head(n) = FischerBurmeister::eval(distance, lambda_n, normal_r) / h;
            residual.tail(2 * n) = friction_rows * v + sliding * lambda_f;

            const Eigen::VectorXd force = state.force - bias(state, q, bias_velocity);
            const Eigen::VectorXd free_velocity = state.v + h * mass_inverse * force;
            const Eigen::VectorXd momentum = mass * (v - free_velocity) - h * jacobian.transpose() * lambda;
            const Eigen::VectorXd b = (jacobian * mass_inverse * momentum - residual) / h;
            const Eigen::MatrixXd system = jacobian * mass_inverse * jacobian.transpose() + compliance +
                                           regularization * Eigen::MatrixXd::Identity(rows, rows);
            const Eigen::VectorXd delta_lambda = system.fullPivLu().solve(b);
            const Eigen::VectorXd delta_v = mass_inverse * (h * jacobian.transpose() * delta_lambda - momentum);
            lambda += step_length * delta_lambda;
            v += step_length * delta_v;
            auto [next_q, next_v] = integrated(state, v);
            q = std::move(next_q);
            bias_velocity = v;
            if ((delta_lambda.norm() < tolerance && delta_v.norm() < tolerance) || i == max_iterations) {
                return {q, next_v};
            }
        }
    }

    void solve(const Cluster &cluster) {
        const ClusterState state = gather(cluster);
        if (cluster.contacts.empty()) {
            const Eigen::VectorXd acceleration =
                massMatrix(state, state.q).ldlt().solve(state.force - bias(state, state.q, state.v));
            const auto [q, v] = integrated(state, state.v + time_step_ * acceleration);
            scatter(state, q, v);
            return;
        }
        const auto [q, v] = solveContacts(state, cluster.contacts);
        scatter(state, q, v);
    }

    Result<Unit, std::string> store() {
        for (const Body &body : bodies_) {
            switch (body.kind) {
            case BodyKind::Rigid: {
                RigidMotion &motion = world_.write<RigidMotion>(body.entity)->get();
                motion.angular_velocity = v_.segment<3>(body.velocity_start);
                motion.linear_velocity = v_.segment<3>(body.linearVelocityStart());
                motion.torque.setZero();
                motion.force.setZero();
                break;
            }
            case BodyKind::Point: {
                PointMotion &motion = world_.write<PointMotion>(body.entity)->get();
                motion.velocity = v_.segment<3>(body.velocity_start);
                motion.force.setZero();
                break;
            }
            case BodyKind::Articulated: {
                Articulation &articulation = world_.write<Articulation>(body.entity)->get();
                articulation.q = q_.segment(body.config_start, body.configSize());
                articulation.v = v_.segment(body.velocity_start, body.velocitySize());
                articulation.tau.setZero();
                if (auto posed = poseLinks(world_, body.entity); posed.is_err()) {
                    return posed;
                }
                continue;
            }
            }
            if (auto placed = world_.set(body.entity, ParentFromLocal{world::Entity{}, poseOf(body, q_)});
                placed.is_err()) {
                return placed;
            }
        }
        return Ok(unit);
    }

    world::World &world_;
    f64 time_step_;
    std::vector<Body> bodies_;
    std::unordered_map<world::Entity, usize> index_;
    Eigen::VectorXd q_;
    Eigen::VectorXd v_;
    Eigen::VectorXd force_;
};

} // namespace

Result<Unit, std::string> simulate(world::World &world, const std::vector<ColliderContact> &contacts, f64 time_step) {
    if (!(time_step > 0.0)) {
        return Err(std::string("a simulation step must be positive"));
    }
    return Step(world, time_step).run(contacts);
}

} // namespace physics
} // namespace vernon

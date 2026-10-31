#include "simulation.h"
#include "articulation.h"
#include "geometry/common/common.hpp"
#include "multibody.h"
#include "physics_traits.h"
#include "utils/numeric.h"
#include "utils/parallel.h"
#include "world/transform_hierarchy.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <limits>
#include <numeric>
#include <tuple>
#include <unordered_map>

namespace vernon {
namespace physics {
namespace {

using Rotation = utils::Rotation<f64, 3>;

const Eigen::Vector3d gravity{0.0, 0.0, -gravity_acc};

/// A side of a joint's range: `gap`, the distance from the joint's position to the side, positive inside the range,
/// grows at `opening` (+1 at a lower side, -1 at an upper one) times the velocity coordinate `index`.
struct JointStop {
    int index{0};
    f64 opening{1.0};
    f64 gap{0.0};
};

/// An articulation's model and the terms of its equations of motion at the step's starting configuration, where they
/// stay: its velocities are expressed in its joints' frames at that configuration.
struct ArticulatedTerms {
    std::shared_ptr<const kinematics::LinkTree> model;
    ColliderPose world_from_root;
    std::unordered_map<world::Entity, int> bone_of;
    /// With the joints' armature, and their damping times the time step, on the diagonal: damping acts on the velocity
    /// at the step's end, which keeps it stable however large it is.
    Eigen::MatrixXd mass;
    Eigen::VectorXd bias;
    /// Each velocity coordinate with dry friction, by its index in the articulation's velocity, and its friction loss.
    std::vector<std::pair<int, f64>> dry_friction;
    std::vector<JointStop> stops;
    std::vector<ColliderPose> world_from_links;
    /// Maps the velocity to each link's, as angular then linear at the link's origin, along the link's axes.
    std::vector<Eigen::MatrixXd> link_jacobians;
};

enum class BodyKind { Rigid, Point, Articulated };

/// A body's slice of its cluster's state. A rigid body's configuration is its orientation quaternion as (w, x, y, z),
/// then the position of its center of mass; its velocity is angular, then that of its center of mass, both along world
/// axes. A particle's are the position and velocity of its center of mass. An articulation's are as in its model.
struct BodyState {
    world::Entity entity;
    BodyKind kind{BodyKind::Rigid};
    BodyInertia inertia;
    /// The orientation a particle keeps.
    Rotation orientation;
    std::shared_ptr<const ArticulatedTerms> articulated;
    int config_start{0};
    int velocity_start{0};
    /// How long it has been still at the step's start; a pushed or driven body never sleeps.
    f64 still_for{0.0};
    bool driven{false};
    bool asleep{false};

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

Eigen::Matrix3d orientationOf(const BodyState &body, const Eigen::VectorXd &q) {
    if (body.kind == BodyKind::Point) {
        return body.orientation.matrix();
    }
    const auto c = q.segment<4>(body.config_start);
    return Eigen::Quaterniond(c(0), c(1), c(2), c(3)).normalized().toRotationMatrix();
}

Eigen::Vector3d centerOf(const BodyState &body, const Eigen::VectorXd &q) { return q.segment<3>(body.positionStart()); }

bool isStill(const BodyState &body, const Eigen::VectorXd &v) {
    const auto velocity = v.segment(body.velocity_start, body.velocitySize());
    switch (body.kind) {
    case BodyKind::Rigid:
        return velocity.head<3>().norm() < still_spin && velocity.tail<3>().norm() < still_speed;
    case BodyKind::Point:
        return velocity.norm() < still_speed;
    case BodyKind::Articulated:
        break;
    }
    return velocity.lpNorm<Eigen::Infinity>() < still_speed;
}

/// The world pose of a rigid body's or particle's frame, or of an articulation's link `bone`.
ColliderPose poseOf(const BodyState &body, const Eigen::VectorXd &q, int bone = 0) {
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

Eigen::MatrixXd massBlock(const BodyState &body, const Eigen::VectorXd &q) {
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
Eigen::VectorXd biasForce(const BodyState &body, const Eigen::VectorXd &q, const Eigen::VectorXd &v) {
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
Eigen::MatrixXd pointJacobian(const BodyState &body, const Eigen::VectorXd &q, int bone, const Eigen::Vector3d &point) {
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

/// Maps the body's velocity to its angular velocity, or its link `bone`'s, along world axes; a particle has none.
Option<Eigen::MatrixXd> angularJacobian(const BodyState &body, int bone) {
    switch (body.kind) {
    case BodyKind::Point:
        return none;
    case BodyKind::Rigid: {
        Eigen::MatrixXd jacobian = Eigen::MatrixXd::Zero(3, 6);
        jacobian.leftCols<3>().setIdentity();
        return jacobian;
    }
    case BodyKind::Articulated:
        break;
    }
    const ArticulatedTerms &terms = *body.articulated;
    return Eigen::MatrixXd(terms.world_from_links[bone].linear() * terms.link_jacobians[bone].topRows<3>());
}

/// Writes into `next_q` and `next_v` the configuration and velocity `time_step` after `q`, where the velocity `v0`
/// becomes `v`. Only an articulation's velocity changes, re-expressed in its joints' moved frames.
void integrate(const BodyState &body, const Eigen::VectorXd &q, const Eigen::VectorXd &v0, const Eigen::VectorXd &v,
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

/// One collider of a contact point: the body it moves with, if any, its link `bone` on an articulation, and its
/// witness point in world space at the start of the step.
struct ContactSide {
    Option<usize> body;
    int bone{0};
    const Collider *collider{nullptr};
    Eigen::Vector3d point;
};

/// A contact point linearized at the start of the step: its rows act on the witness points found then, and its gap
/// after the step is `distance + h * normal_row * v`. The witnesses must not be carried along as points of the bodies,
/// since on a rolling curved surface the touching point slides over the body, and a carried point would lag behind
/// it and lever the normal force into a spurious torque.
struct ContactConstraint {
    ContactSide a;
    ContactSide b;
    f64 distance{0.0};
    /// From `b` to `a`.
    Eigen::Vector3d normal;
    Eigen::Vector3d tangent;
    Eigen::Vector3d bitangent;
    f64 friction{0.0};
    f64 torsional{0.0};
    f64 rolling{0.0};
    f64 restitution{0.0};
    /// The contact's Kelvin-Voigt stiffness and dissipation time, its damping over its stiffness; a stiffness of 0 is
    /// rigid.
    f64 stiffness{0.0};
    f64 dissipation{0.0};
};

/// Bodies that contacts join, and those contacts; `bodies` indexes the step's bodies.
struct Cluster {
    std::vector<usize> bodies;
    std::vector<ContactConstraint> contacts;
};

/// Two materials' `field`, combined by the later of their modes `combine`.
f64 combined(const ContactMaterial &a, const ContactMaterial &b, f64 ContactMaterial::*field,
             ContactMaterial::CombineMode ContactMaterial::*combine) {
    const f64 x = a.*field;
    const f64 y = b.*field;
    switch (std::max(a.*combine, b.*combine)) {
    case ContactMaterial::Min:
        return std::min(x, y);
    case ContactMaterial::Max:
        return std::max(x, y);
    case ContactMaterial::Multiply:
        return x * y;
    case ContactMaterial::Average:
        break;
    }
    return 0.5 * (x + y);
}

/// The stiffness of two materials' springs in series, a rigid one (of stiffness 0) adding no compliance, and the sum of
/// their dissipation times, as Drake combines them.
std::pair<f64, f64> combinedCompliance(const ContactMaterial &a, const ContactMaterial &b) {
    const auto dissipation = [](const ContactMaterial &material) {
        return material.contact_stiffness > 0.0 ? material.contact_damping / material.contact_stiffness : 0.0;
    };
    const f64 ka = a.contact_stiffness;
    const f64 kb = b.contact_stiffness;
    const f64 stiffness = ka > 0.0 && kb > 0.0 ? ka * kb / (ka + kb) : std::max(ka, kb);
    return {stiffness, dissipation(a) + dissipation(b)};
}

/// SAP's near-rigid parameter: a rigid constraint oscillates over this many steps, the stiffest the step resolves.
constexpr f64 near_rigid = 1.0;
/// The friction and dry-friction regularization relative to the Delassus diagonal: the slip a sticking contact creeps
/// at, relative to the velocity change of its impulse.
constexpr f64 friction_regularization = 1e-3;

/// A friction cone has at most a normal, two tangent, a torsional and two rolling rows.
constexpr int max_cone_rows = 6;
using SmallVector = Eigen::Matrix<f64, Eigen::Dynamic, 1, 0, max_cone_rows, 1>;
using SmallMatrix = Eigen::Matrix<f64, Eigen::Dynamic, Eigen::Dynamic, 0, max_cone_rows, max_cone_rows>;

/// A constraint as SAP poses it (Castro et al., "An Unconstrained Convex Formulation of Compliant Contact", 2022): its
/// rows map the velocity to its constraint velocity `vc`, and its impulse is the projection of
/// `y = R^-1 (stabilization - vc)` onto its set in the norm of its diagonal regularization `R`.
struct SapConstraint {
    enum class Set : u8 { FrictionCone, NonNegative, Interval };
    /// The rows on one body of the cluster, `body`: they act on the cluster velocity's entries from `start`.
    struct Block {
        usize body{0};
        int start{0};
        Eigen::MatrixXd rows;
    };

    Set set{Set::NonNegative};
    /// The rows on the one or two bodies the constraint acts on, at least one; they are zero on the cluster's other
    /// bodies. A friction cone's rows are its normal's, then its two tangents', then any of the relative spin about the
    /// normal and the relative rolling about the tangents; the other sets are of one row. The cone is elliptic, the
    /// friction impulses `f_i` bounded by `|(f_i / mu_i)_i| <= f_normal`, and each row past the tangents is regularized
    /// by the tangents' `R_t mu_t^2 / mu_i^2`, as MuJoCo does, which makes it circular in the norm of the
    /// regularization and so keeps its projection analytic.
    std::array<Block, 2> blocks;
    int block_count{0};
    SmallVector regularization;
    SmallVector stabilization;
    /// A friction cone's sliding friction coefficient, or an interval's half width.
    f64 bound{0.0};

    /// Adds `rows` on `body`, to its block if it has one.
    void add(usize body, int start, const Eigen::MatrixXd &rows) {
        for (int i = 0; i < block_count; ++i) {
            if (blocks[i].body == body) {
                blocks[i].rows += rows;
                return;
            }
        }
        VERNON_EXPECT(block_count < static_cast<int>(blocks.size()), "a constraint acts on at most two bodies");
        blocks[block_count++] = Block{body, start, rows};
    }
    /// `J x` for the cluster's velocity `x`.
    SmallVector apply(const Eigen::VectorXd &x) const {
        SmallVector result = SmallVector::Zero(blocks[0].rows.rows());
        for (int i = 0; i < block_count; ++i) {
            const Block &block = blocks[i];
            result.noalias() += block.rows * x.segment(block.start, block.rows.cols());
        }
        return result;
    }
    /// `out += J^T y`.
    void addTransposed(const SmallVector &y, Eigen::VectorXd &out) const {
        for (int i = 0; i < block_count; ++i) {
            const Block &block = blocks[i];
            out.segment(block.start, block.rows.cols()).noalias() += block.rows.transpose() * y;
        }
    }
    /// `out += J^T G J`, block by block.
    void addCongruent(const SmallMatrix &g, Eigen::MatrixXd &out) const {
        for (int j = 0; j < block_count; ++j) {
            const Eigen::MatrixXd right = g * blocks[j].rows;
            for (int i = 0; i < block_count; ++i) {
                out.block(blocks[i].start, blocks[j].start, blocks[i].rows.cols(), blocks[j].rows.cols()).noalias() +=
                    blocks[i].rows.transpose() * right;
            }
        }
    }
};

/// A constraint's impulse at constraint velocity `velocity`, and `G = -d impulse / d velocity`, which is symmetric and
/// positive semidefinite since the projection is onto a convex set.
struct Projected {
    SmallVector impulse;
    SmallMatrix hessian;
};

Projected project(const SapConstraint &constraint, const SmallVector &velocity) {
    const SmallVector &r = constraint.regularization;
    const SmallVector y = (constraint.stabilization - velocity).cwiseQuotient(r);
    const auto size = y.size();
    Projected result{SmallVector::Zero(size), SmallMatrix::Zero(size, size)};
    switch (constraint.set) {
    case SapConstraint::Set::NonNegative:
        if (y(0) > 0.0) {
            result.impulse(0) = y(0);
            result.hessian(0, 0) = 1.0 / r(0);
        }
        return result;
    case SapConstraint::Set::Interval:
        if (std::abs(y(0)) < constraint.bound) {
            result.impulse(0) = y(0);
            result.hessian(0, 0) = 1.0 / r(0);
        } else {
            result.impulse(0) = std::copysign(constraint.bound, y(0));
        }
        return result;
    case SapConstraint::Set::FrictionCone:
        break;
    }
    // In the coordinates `R^(1/2) y` the projection is Euclidean, onto the circular cone of slope `mu * sqrt(Rt / Rn)`.
    const SmallVector root = r.cwiseSqrt();
    const SmallVector scaled = y.cwiseProduct(root);
    const f64 mu = constraint.bound * std::sqrt(r(1) / r(0));
    const f64 normal = scaled(0);
    const auto frictions = size - 1;
    const SmallVector tangent = scaled.tail(frictions);
    const f64 slip = tangent.norm();
    SmallVector projected = SmallVector::Zero(size);
    SmallMatrix derivative = SmallMatrix::Zero(size, size);
    if (slip <= mu * normal) {
        projected = scaled;
        derivative.setIdentity();
    } else if (mu * slip > -normal) {
        const SmallVector direction = tangent / slip;
        const f64 denominator = 1.0 + mu * mu;
        const f64 pressed = (normal + mu * slip) / denominator;
        projected(0) = pressed;
        projected.tail(frictions) = mu * pressed * direction;
        derivative(0, 0) = 1.0 / denominator;
        derivative.block(0, 1, 1, frictions) = mu * direction.transpose() / denominator;
        derivative.block(1, 0, frictions, 1) = mu * direction / denominator;
        const SmallMatrix along = direction * direction.transpose();
        derivative.block(1, 1, frictions, frictions) =
            mu * mu / denominator * along + mu * pressed / slip * (SmallMatrix::Identity(frictions, frictions) - along);
    }
    const SmallVector inverse_root = root.cwiseInverse();
    result.impulse = projected.cwiseProduct(inverse_root);
    result.hessian = inverse_root.asDiagonal() * derivative * inverse_root.asDiagonal();
    return result;
}

/// The step along `direction` from `v` minimizing SAP's cost, by a safeguarded Newton search for the root of the
/// cost's derivative, which grows along the line since the cost is convex. `slope` is the derivative at `v`.
f64 lineSearch(const Eigen::MatrixXd &dynamics, const Eigen::VectorXd &free_velocity,
               const std::vector<SapConstraint> &constraints, const Eigen::VectorXd &v,
               const Eigen::VectorXd &direction, f64 slope) {
    constexpr f64 max_step = 1.5;
    constexpr f64 tolerance = 1e-8;
    constexpr int max_iterations = 100;
    const Eigen::VectorXd dynamics_direction = dynamics * direction;
    const f64 curvature = direction.dot(dynamics_direction);
    const f64 offset = (v - free_velocity).dot(dynamics_direction);
    std::vector<SmallVector> velocities;
    std::vector<SmallVector> changes;
    velocities.reserve(constraints.size());
    changes.reserve(constraints.size());
    for (const SapConstraint &constraint : constraints) {
        velocities.emplace_back(constraint.apply(v));
        changes.emplace_back(constraint.apply(direction));
    }
    const auto derivatives = [&](f64 step) {
        f64 first = offset + step * curvature;
        f64 second = curvature;
        for (usize i = 0; i < constraints.size(); ++i) {
            const Projected projected = project(constraints[i], velocities[i] + step * changes[i]);
            first -= projected.impulse.dot(changes[i]);
            second += changes[i].dot(projected.hessian * changes[i]);
        }
        return std::pair<f64, f64>{first, second};
    };
    if (derivatives(max_step).first <= 0.0) {
        return max_step;
    }
    f64 low = 0.0;
    f64 high = max_step;
    f64 step = 1.0;
    for (int i = 0; i < max_iterations; ++i) {
        const auto [first, second] = derivatives(step);
        if (std::abs(first) <= tolerance * std::abs(slope)) {
            break;
        }
        (first < 0.0 ? low : high) = step;
        const f64 newton = second > 0.0 ? step - first / second : low - 1.0;
        step = newton > low && newton < high ? newton : 0.5 * (low + high);
        if (high - low <= tolerance * max_step) {
            break;
        }
    }
    return step;
}

/// The velocity minimizing SAP's convex cost `1/2 |v - v*|_A^2 + sum_i l_i(J_i v)`, whose gradient
/// `A (v - v*) - sum_i J_i^T impulse_i` is the momentum balance: Newton's method with an exact line search, stopping
/// once the balance holds relative to the momentum and the impulses, each scaled by `diag(A)^(-1/2)`.
Eigen::VectorXd solveSap(const Eigen::MatrixXd &dynamics, const Eigen::VectorXd &free_velocity,
                         const std::vector<SapConstraint> &constraints) {
    constexpr f64 relative_tolerance = 1e-6;
    constexpr f64 absolute_tolerance = 1e-14;
    constexpr int max_iterations = 100;
    const Eigen::VectorXd scale = dynamics.diagonal().cwiseSqrt().cwiseInverse();
    Eigen::VectorXd v = free_velocity;
    const auto size = v.size();
    // Reused across iterations: the Hessian and its factorization are the step's largest buffers.
    Eigen::VectorXd impulses(size);
    Eigen::VectorXd gradient(size);
    Eigen::VectorXd direction(size);
    Eigen::MatrixXd hessian(size, size);
    Eigen::LDLT<Eigen::MatrixXd> factored(size);
    for (int i = 0; i < max_iterations; ++i) {
        impulses.setZero();
        hessian = dynamics;
        for (const SapConstraint &constraint : constraints) {
            const Projected projected = project(constraint, constraint.apply(v));
            constraint.addTransposed(projected.impulse, impulses);
            constraint.addCongruent(projected.hessian, hessian);
        }
        gradient.noalias() = dynamics * (v - free_velocity);
        gradient -= impulses;
        const f64 momentum = scale.cwiseProduct(dynamics * v).norm();
        if (scale.cwiseProduct(gradient).norm() <=
            absolute_tolerance + relative_tolerance * std::max(momentum, scale.cwiseProduct(impulses).norm())) {
            break;
        }
        factored.compute(hessian);
        direction = -factored.solve(gradient);
        v += lineSearch(dynamics, free_velocity, constraints, v, direction, gradient.dot(direction)) * direction;
    }
    return v;
}

class Step {
public:
    Step(SimulationAccess world, f64 time_step) : world_(world), time_step_(time_step) {}

    Result<Unit, std::string> run(const std::vector<ColliderContact> &contacts) {
        if (auto loaded = loadBodies(); loaded.is_err()) {
            return loaded;
        }
        std::vector<ContactConstraint> constraints;
        for (const ColliderContact &contact : contacts) {
            if (auto made = makeConstraints(contact, constraints); made.is_err()) {
                return made;
            }
        }
        const std::vector<Cluster> found = clusters(std::move(constraints));
        std::vector<const Cluster *> awake;
        for (const Cluster &cluster : found) {
            if (!sleeps(cluster)) {
                awake.push_back(&cluster);
                continue;
            }
            for (const usize body : cluster.bodies) {
                bodies_[body].asleep = true;
            }
        }
        solveAll(std::move(awake));
        return store();
    }

private:
    /// The solve's rough cost: its dense factorizations grow with the cube of the cluster's rows and velocities.
    f64 cost(const Cluster &cluster) const {
        f64 size = 3.0 * static_cast<f64>(cluster.contacts.size());
        for (const usize body : cluster.bodies) {
            size += bodies_[body].velocitySize();
        }
        return size * size * size;
    }

    /// Solves the clusters, which share no body, concurrently: each reads the step's start state and writes only its
    /// own bodies' slices of `q_` and `v_`, so the result does not depend on the order. Threads take the costliest
    /// first, so none starts a large cluster last and finishes alone.
    void solveAll(std::vector<const Cluster *> awake) {
        // Below this many clusters, waking the workers costs more than it saves.
        constexpr usize parallel_clusters = 8;
        if (awake.size() < parallel_clusters) {
            for (const Cluster *cluster : awake) {
                solve(*cluster);
            }
            return;
        }
        std::vector<std::pair<f64, const Cluster *>> ordered;
        ordered.reserve(awake.size());
        for (const Cluster *cluster : awake) {
            ordered.emplace_back(cost(*cluster), cluster);
        }
        std::sort(ordered.begin(), ordered.end(), [](const auto &a, const auto &b) { return a.first > b.first; });
        std::atomic<usize> next{0};
        const auto work = [&] {
            for (usize i = next.fetch_add(1); i < ordered.size(); i = next.fetch_add(1)) {
                solve(*ordered[i].second);
            }
        };
        const usize helpers = std::min(utils::TaskGraphManager::workerNum(), ordered.size()) - 1;
        std::vector<utils::TaskHandle> handles;
        handles.reserve(helpers);
        for (usize i = 0; i < helpers; ++i) {
            handles.push_back(utils::TaskGraphManager::createTask(utils::ExecThreadKind::WorkerThread, work));
        }
        work();
        for (const utils::TaskHandle handle : handles) {
            utils::TaskGraphManager::complete(handle);
        }
    }

    Result<Unit, std::string> loadBodies() {
        std::vector<world::Entity> found;
        world_.each<Body>([&](const Body &body) { found.push_back(body.entity()); });
        for (const world::Entity entity : found) {
            auto body = world_.has<Articulation>(entity) ? loadArticulation(entity) : loadBody(entity);
            if (body.is_err()) {
                return Err("body " + std::move(body).unwrap_err());
            }
            BodyState &loaded = body.unwrap();
            const auto rest = world_.get<Rest>(entity);
            loaded.still_for = rest && isStill(loaded, v_) ? rest->get().still_for : 0.0;
            index_.emplace(entity, bodies_.size());
            bodies_.push_back(std::move(body).unwrap());
        }
        return Ok(unit);
    }

    /// Whether the cluster sleeps this step: it rests on contacts and each of its bodies has been still long enough.
    bool sleeps(const Cluster &cluster) const {
        return !cluster.contacts.empty() && std::all_of(cluster.bodies.begin(), cluster.bodies.end(), [&](usize body) {
            return bodies_[body].still_for >= rest_time && !bodies_[body].driven;
        });
    }

    /// Appends a body's state of `config_size` and `velocity_size` entries, uninitialized.
    void reserve(BodyState &body, int config_size, int velocity_size) {
        body.config_start = static_cast<int>(q_.size());
        body.velocity_start = static_cast<int>(v_.size());
        q_.conservativeResize(q_.size() + config_size);
        v_.conservativeResize(v_.size() + velocity_size);
        force_.conservativeResize(force_.size() + velocity_size);
    }

    Result<BodyState, std::string> loadArticulation(world::Entity entity) {
        auto root = world_.cast<ArticulationRoot>(entity);
        if (!root) {
            return Err(std::move(root).unwrap_err());
        }
        const Articulation &state = root.unwrap().state();
        const kinematics::KinematicGraph &graph = state.model->kinematicGraph();

        auto terms = std::make_shared<ArticulatedTerms>();
        terms->model = state.model;
        terms->world_from_root = root.unwrap().worldFromRoot();
        const std::vector<kinematics::JointPose> root_from_links = graph.basePoses(state.q);
        for (int bone = 0; bone < graph.boneCount(); ++bone) {
            terms->bone_of.emplace(state.links[bone], bone);
            terms->world_from_links.push_back(terms->world_from_root * root_from_links[bone]);
        }
        // `integration` re-expresses a floating joint's body-frame twist in the moved frame, which turns its linear
        // part by -w x v over the step. The bias must leave that rate out, or the turn is applied twice and pumps
        // energy into a link whose center of mass is off its origin, so it is the bias at that acceleration.
        Eigen::VectorXd frame_rate = Eigen::VectorXd::Zero(graph.degreeOfFreedom());
        for (int bone = 1; bone < graph.boneCount(); ++bone) {
            if (graph.getJointParamById(bone)->type() == kinematics::JointParamType::Floating) {
                const int start = graph.stateOffset(bone).second;
                frame_rate.segment<3>(start + 3) = -state.v.segment<3>(start).cross(state.v.segment<3>(start + 3));
            }
        }
        const MultibodyMinimalCoordinates<f64> dynamics(state.model.get());
        IKResult<f64> kinematics = dynamics.inverseKinematics(frame_rate, state.v, state.q);
        terms->mass = dynamics.calcInertiaTerm(kinematics.X, kinematics.joint_param, state.q);
        terms->bias = std::move(kinematics.tau);
        terms->link_jacobians = std::move(kinematics.Jacobi);
        Eigen::VectorXd force = state.tau;
        const usize motors = motor_forces_.size();
        if (auto joints = loadJoints(state, *terms, force); joints.is_err()) {
            return Err(std::move(joints).unwrap_err());
        }

        BodyState body{entity, BodyKind::Articulated};
        body.driven = motor_forces_.size() > motors || !state.tau.isZero(0.0);
        body.articulated = std::move(terms);
        reserve(body, body.configSize(), body.velocitySize());
        q_.segment(body.config_start, body.configSize()) = state.q;
        v_.segment(body.velocity_start, body.velocitySize()) = state.v;
        force_.segment(body.velocity_start, body.velocitySize()) = force;
        return Ok(std::move(body));
    }

    static void addStops(const kinematics::JointParam &param, int index, f64 position, std::vector<JointStop> &stops) {
        const kinematics::JointLimit *limit = nullptr;
        if (const auto *revolute = param.as<kinematics::RevoluteJointParam>()) {
            limit = &revolute->limit();
        } else if (const auto *prismatic = param.as<kinematics::PrismaticJointParam>()) {
            limit = &prismatic->limit();
        }
        if (limit == nullptr) {
            return;
        }
        if (limit->lower > std::numeric_limits<f64>::lowest()) {
            stops.push_back({index, 1.0, position - limit->lower});
        }
        if (limit->upper < std::numeric_limits<f64>::max()) {
            stops.push_back({index, -1.0, limit->upper - position});
        }
    }

    /// Adds each joint's armature and damping to the articulation's mass, its damping, spring and actuator to `force`,
    /// and collects its dry friction and range.
    Result<Unit, std::string> loadJoints(const Articulation &state, ArticulatedTerms &terms, Eigen::VectorXd &force) {
        const kinematics::KinematicGraph &graph = state.model->kinematicGraph();
        for (int bone = 1; bone < graph.boneCount(); ++bone) {
            const world::Entity entity = state.joints[bone];
            if (!entity.valid()) {
                continue;
            }
            const std::string described = "joint " + world::describe(entity);
            const auto joint = world_.get<Joint>(entity);
            if (!joint) {
                return Err(described + " is no longer a joint");
            }
            const JointDynamics &dynamics = joint->get().dynamics;
            const std::array<f64, 4> passive{dynamics.damping, dynamics.frictionloss, dynamics.stiffness,
                                             dynamics.armature};
            if (!std::all_of(passive.begin(), passive.end(),
                             [](f64 value) { return std::isfinite(value) && value >= 0.0; }) ||
                !std::isfinite(dynamics.springref)) {
                return Err(described + " has damping, friction loss, stiffness or armature that is negative or not " +
                           "finite, or a spring reference that is not finite");
            }
            const auto actuator = world_.get<Actuator>(entity);
            const int dof = graph.getJointParamById(bone)->dof();
            if ((dynamics.stiffness != 0.0 || actuator) && dof != 1) {
                return Err(described + " has a spring or an actuator but more or fewer than one degree of freedom");
            }
            const auto [config, velocity] = graph.stateOffset(bone);
            for (int index = velocity; index < velocity + dof; ++index) {
                terms.mass(index, index) += dynamics.armature + time_step_ * dynamics.damping;
                force(index) -= dynamics.damping * state.v(index);
                if (dynamics.frictionloss > 0.0) {
                    terms.dry_friction.emplace_back(index, dynamics.frictionloss);
                }
            }
            if (dof != 1) {
                continue;
            }
            addStops(*graph.getJointParamById(bone), velocity, state.q(config), terms.stops);
            force(velocity) -= dynamics.stiffness * (state.q(config) - dynamics.springref);
            if (actuator) {
                const f64 motor = motorForce(actuator->get(), state.q(config), state.v(velocity));
                force(velocity) += actuator->get().gear * motor;
                motor_forces_.emplace_back(entity, motor);
            }
        }
        return Ok(unit);
    }

    Result<BodyState, std::string> loadBody(world::Entity entity) {
        auto free_body = world_.cast<FreeBody>(entity);
        if (!free_body) {
            return Err(std::move(free_body).unwrap_err());
        }
        const FreeBody &found = free_body.unwrap();
        const ColliderPose &pose = found.worldFromBody();

        BodyState body{entity, found.rigid() ? BodyKind::Rigid : BodyKind::Point, found.inertia(), pose.rotation()};
        reserve(body, body.configSize(), body.velocitySize());
        q_.segment<3>(body.positionStart()) = pose.mapPoint(body.inertia.center);
        if (found.rigid()) {
            const Eigen::Quaterniond orientation(pose.linear());
            q_.segment<4>(body.config_start) << orientation.w(), orientation.x(), orientation.y(), orientation.z();
            const RigidMotion &motion = found.get<RigidMotion>();
            v_.segment<6>(body.velocity_start) << motion.angular_velocity, motion.linear_velocity;
            force_.segment<6>(body.velocity_start) << motion.torque, motion.force;
        } else {
            const PointMotion &motion = found.get<PointMotion>();
            v_.segment<3>(body.velocity_start) = motion.velocity;
            force_.segment<3>(body.velocity_start) = motion.force;
        }
        body.driven = !force_.segment(body.velocity_start, body.velocitySize()).isZero(0.0);
        return Ok(std::move(body));
    }

    /// \brief the side of `collider` touching at the world point `point`
    Result<ContactSide, std::string> makeSide(world::Entity collider, const Option<world::Entity> &body,
                                              const Eigen::Vector3d &point) {
        auto placed = world_.cast<PlacedCollider>(collider);
        if (!placed) {
            return Err("contact collider " + std::move(placed).unwrap_err());
        }
        const Collider *shape = &placed.unwrap().collider();
        if (!body) {
            return Ok(ContactSide{none, 0, shape, point});
        }
        const auto found = index_.find(*body);
        if (found == index_.end()) {
            return Err("contact body " + world::describe(*body) + " is not a body");
        }
        const BodyState &moving = bodies_[found->second];
        int bone = 0;
        if (moving.kind == BodyKind::Articulated) {
            auto link = linkOf(moving, collider);
            if (!link) {
                return Err("collider " + world::describe(collider) + " sits on no link of " + world::describe(*body));
            }
            bone = *link;
        }
        return Ok(ContactSide{found->second, bone, shape, point});
    }

    /// The link of an articulation that `collider` moves with: its nearest spatial ancestor, itself included, among the
    /// links.
    Option<int> linkOf(const BodyState &articulation, world::Entity collider) const {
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

    /// \brief one constraint per point of the contact's manifold
    Result<Unit, std::string> makeConstraints(const ColliderContact &contact, std::vector<ContactConstraint> &out) {
        const std::string pair =
            "colliders " + world::describe(contact.collider_a) + " and " + world::describe(contact.collider_b);
        if (contact.manifold.points.empty()) {
            return Err(pair + " have no contact points");
        }
        if (!contact.body_a && !contact.body_b) {
            return Err(pair + " are both static");
        }
        const Eigen::Vector3d normal = contact.manifold.normal.normalized();
        const auto [tangent, bitangent] = geometry::getOrthogonalVectors<f64, 3>(normal);
        for (const geometry::ContactPointd &point : contact.manifold.points) {
            auto a = makeSide(contact.collider_a, contact.body_a, point.witness_a);
            if (a.is_err()) {
                return Err(std::move(a).unwrap_err());
            }
            auto b = makeSide(contact.collider_b, contact.body_b, point.witness_b);
            if (b.is_err()) {
                return Err(std::move(b).unwrap_err());
            }
            ContactConstraint constraint{
                std::move(a).unwrap(), std::move(b).unwrap(), point.distance, normal, tangent, bitangent};
            const ContactMaterial &on_a = constraint.a.collider->material;
            const ContactMaterial &on_b = constraint.b.collider->material;
            constexpr auto friction_combine = &ContactMaterial::friction_combine;
            constraint.friction = combined(on_a, on_b, &ContactMaterial::dynamic_friction, friction_combine);
            constraint.torsional = combined(on_a, on_b, &ContactMaterial::torsional_friction, friction_combine);
            constraint.rolling = combined(on_a, on_b, &ContactMaterial::rolling_friction, friction_combine);
            constraint.restitution =
                combined(on_a, on_b, &ContactMaterial::restitution, &ContactMaterial::restitution_combine);
            std::tie(constraint.stiffness, constraint.dissipation) = combinedCompliance(on_a, on_b);
            out.push_back(std::move(constraint));
        }
        return Ok(unit);
    }

    /// Groups the bodies the contacts join; a body no contact touches is a cluster of its own. Records each body's
    /// index in its cluster in `local_`.
    std::vector<Cluster> clusters(std::vector<ContactConstraint> constraints) {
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
        local_.resize(bodies_.size());
        for (usize body = 0; body < bodies_.size(); ++body) {
            const auto [found, added] = cluster_of.emplace(find(body), result.size());
            if (added) {
                result.emplace_back();
            }
            local_[body] = result[found->second].bodies.size();
            result[found->second].bodies.push_back(body);
        }
        for (ContactConstraint &constraint : constraints) {
            const usize body = constraint.a.body ? *constraint.a.body : *constraint.b.body;
            result[cluster_of.at(find(body))].contacts.push_back(std::move(constraint));
        }
        return result;
    }

    /// A cluster's bodies with their state gathered into vectors of its own. `sources[i]` is the step's index of
    /// `bodies[i]`, and `local_` maps it back.
    struct ClusterState {
        std::vector<BodyState> bodies;
        std::vector<usize> sources;
        Eigen::VectorXd q;
        Eigen::VectorXd v;
        Eigen::VectorXd force;
        /// The articulations' dry friction and joint ranges, by index in the cluster's velocity.
        std::vector<std::pair<int, f64>> dry_friction;
        std::vector<JointStop> stops;
    };

    ClusterState gather(const Cluster &cluster) const {
        ClusterState state;
        int config_length = 0;
        int dof = 0;
        state.bodies.reserve(cluster.bodies.size());
        state.sources.reserve(cluster.bodies.size());
        for (const usize source : cluster.bodies) {
            BodyState body = bodies_[source];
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
            const BodyState &from = bodies_[state.sources[i]];
            const BodyState &to = state.bodies[i];
            state.q.segment(to.config_start, to.configSize()) = q_.segment(from.config_start, from.configSize());
            state.v.segment(to.velocity_start, to.velocitySize()) =
                v_.segment(from.velocity_start, from.velocitySize());
            state.force.segment(to.velocity_start, to.velocitySize()) =
                force_.segment(from.velocity_start, from.velocitySize());
            if (to.kind == BodyKind::Articulated) {
                for (const auto &[index, frictionloss] : to.articulated->dry_friction) {
                    state.dry_friction.emplace_back(to.velocity_start + index, frictionloss);
                }
                for (JointStop stop : to.articulated->stops) {
                    stop.index += to.velocity_start;
                    state.stops.push_back(stop);
                }
            }
        }
        return state;
    }

    void scatter(const ClusterState &state, const Eigen::VectorXd &q, const Eigen::VectorXd &v) {
        for (usize i = 0; i < state.bodies.size(); ++i) {
            const BodyState &from = state.bodies[i];
            const BodyState &to = bodies_[state.sources[i]];
            q_.segment(to.config_start, to.configSize()) = q.segment(from.config_start, from.configSize());
            v_.segment(to.velocity_start, to.velocitySize()) = v.segment(from.velocity_start, from.velocitySize());
        }
    }

    static Eigen::MatrixXd massMatrix(const ClusterState &state, const Eigen::VectorXd &q) {
        Eigen::MatrixXd mass = Eigen::MatrixXd::Zero(state.v.size(), state.v.size());
        for (const BodyState &body : state.bodies) {
            mass.block(body.velocity_start, body.velocity_start, body.velocitySize(), body.velocitySize()) =
                massBlock(body, q);
        }
        return mass;
    }

    static Eigen::VectorXd bias(const ClusterState &state, const Eigen::VectorXd &q, const Eigen::VectorXd &v) {
        Eigen::VectorXd result(state.v.size());
        for (const BodyState &body : state.bodies) {
            result.segment(body.velocity_start, body.velocitySize()) = biasForce(body, q, v);
        }
        return result;
    }

    /// The configuration and velocity a step after the cluster's start, where its velocity becomes `v`.
    std::pair<Eigen::VectorXd, Eigen::VectorXd> integrated(const ClusterState &state, const Eigen::VectorXd &v) const {
        Eigen::VectorXd next_q = state.q;
        Eigen::VectorXd next_v = v;
        for (const BodyState &body : state.bodies) {
            integrate(body, state.q, state.v, v, time_step_, next_q, next_v);
        }
        return {std::move(next_q), std::move(next_v)};
    }

    /// Which turning rows a contact's cone has past its sliding ones, and the friction coefficient of each row past its
    /// normal: the tangents', then the spin's, then the two rollings'.
    struct ConeRows {
        bool spins{false};
        bool rolls{false};
        SmallVector frictions;
    };

    /// A contact spins and rolls with friction where those coefficients are not 0, its sliding friction is not 0 and
    /// one of its sides turns.
    ConeRows coneRows(const ClusterState &state, const ContactConstraint &contact) const {
        const auto turns = [&](const ContactSide &side) {
            return side.body && state.bodies[local_[*side.body]].kind != BodyKind::Point;
        };
        const bool turning = contact.friction > 0.0 && (turns(contact.a) || turns(contact.b));
        ConeRows cone{turning && contact.torsional > 0.0, turning && contact.rolling > 0.0, {}};
        cone.frictions.resize(2 + (cone.spins ? 1 : 0) + (cone.rolls ? 2 : 0));
        cone.frictions.head<2>().setConstant(contact.friction);
        if (cone.spins) {
            cone.frictions(2) = contact.torsional;
        }
        if (cone.rolls) {
            cone.frictions.tail<2>().setConstant(contact.rolling);
        }
        return cone;
    }

    /// Adds to `constraint` the contact's normal, tangent and bitangent rows at the start of the step, then its
    /// relative spin about the normal and rolling about the tangents where `cone` has them.
    void addContactRows(const ClusterState &state, const ContactConstraint &contact, const ConeRows &cone,
                        SapConstraint &constraint) const {
        Eigen::Matrix3d directions;
        directions << contact.normal.transpose(), contact.tangent.transpose(), contact.bitangent.transpose();
        Eigen::MatrixXd turn_directions(0, 3);
        if (cone.spins && cone.rolls) {
            turn_directions = directions;
        } else if (cone.spins) {
            turn_directions = directions.topRows<1>();
        } else if (cone.rolls) {
            turn_directions = directions.bottomRows<2>();
        }
        const auto add = [&](const ContactSide &side, f64 sign) {
            if (!side.body) {
                return;
            }
            const usize local = local_[*side.body];
            const BodyState &body = state.bodies[local];
            Eigen::MatrixXd rows = Eigen::MatrixXd::Zero(1 + cone.frictions.size(), body.velocitySize());
            rows.topRows<3>() = sign * directions * pointJacobian(body, state.q, side.bone, side.point);
            if (const auto angular = angularJacobian(body, side.bone); angular && turn_directions.rows() > 0) {
                rows.bottomRows(turn_directions.rows()) = sign * turn_directions * *angular;
            }
            constraint.add(local, body.velocity_start, rows);
        };
        add(contact.a, 1.0);
        add(contact.b, -1.0);
    }

    /// Each body's inverse mass block: the cluster's mass matrix is block diagonal, one block per body, so its inverse
    /// is too.
    static std::vector<Eigen::MatrixXd> inverseMasses(const ClusterState &state, const Eigen::MatrixXd &mass) {
        std::vector<Eigen::MatrixXd> inverses;
        inverses.reserve(state.bodies.size());
        for (const BodyState &body : state.bodies) {
            const auto size = body.velocitySize();
            const auto block = mass.block(body.velocity_start, body.velocity_start, size, size);
            if (body.kind == BodyKind::Point) {
                inverses.emplace_back(Eigen::MatrixXd::Identity(size, size) / block(0, 0));
            } else {
                inverses.emplace_back(Eigen::LDLT<Eigen::MatrixXd>(block).solve(Eigen::MatrixXd::Identity(size, size)));
            }
        }
        return inverses;
    }

    /// The Delassus operator `J A^-1 J^T` of the constraint's first `rows` rows, summed over the bodies it acts on.
    static Eigen::MatrixXd delassus(const SapConstraint &constraint, const std::vector<Eigen::MatrixXd> &inverses,
                                    Eigen::Index rows) {
        Eigen::MatrixXd result = Eigen::MatrixXd::Zero(rows, rows);
        for (int i = 0; i < constraint.block_count; ++i) {
            const auto &block = constraint.blocks[i];
            const auto top = block.rows.topRows(rows);
            result.noalias() += top * inverses[block.body] * top.transpose();
        }
        return result;
    }

    /// The cluster's constraints as SAP poses them. A rigid contact or joint range is near-rigid: its regularization
    /// makes it as stiff as the step resolves, and its dissipation damps it critically. A compliant contact is a
    /// Kelvin-Voigt spring and damper, stiffened to near-rigid where it would be stiffer.
    std::vector<SapConstraint> sapConstraints(const ClusterState &state, const std::vector<ContactConstraint> &contacts,
                                              const std::vector<Eigen::MatrixXd> &inverses,
                                              const Eigen::VectorXd &free_velocity) const {
        const f64 h = time_step_;
        const f64 near_rigid_scale = near_rigid * near_rigid / (4.0 * EIGEN_PI * EIGEN_PI);
        const f64 near_rigid_dissipation = near_rigid * h / EIGEN_PI;
        std::vector<SapConstraint> result;
        result.reserve(contacts.size() + state.stops.size() + state.dry_friction.size());
        for (const ContactConstraint &contact : contacts) {
            SapConstraint constraint;
            constraint.set = SapConstraint::Set::FrictionCone;
            const ConeRows cone = coneRows(state, contact);
            addContactRows(state, contact, cone, constraint);
            // Each direction is regularized by its own Delassus diagonal: their mean would let a body's rotational
            // compliance at a long lever soften its normal far past near-rigid.
            const Eigen::MatrixXd w = delassus(constraint, inverses, 3);
            const f64 tangential = friction_regularization * 0.5 * (w(1, 1) + w(2, 2));
            f64 normal = near_rigid_scale * w(0, 0);
            f64 dissipation = near_rigid_dissipation;
            bool rigid = true;
            if (contact.stiffness > 0.0) {
                const f64 compliant = 1.0 / (h * contact.stiffness * (h + contact.dissipation));
                if (compliant > normal) {
                    normal = compliant;
                    dissipation = contact.dissipation;
                    rigid = false;
                }
            }
            const auto size = constraint.blocks[0].rows.rows();
            constraint.regularization.resize(size);
            constraint.regularization(0) = normal;
            constraint.regularization.segment<2>(1).setConstant(tangential);
            for (Eigen::Index i = 3; i < size; ++i) {
                const f64 ratio = contact.friction / cone.frictions(i - 1);
                constraint.regularization(i) = tangential * ratio * ratio;
            }
            constraint.stabilization = SmallVector::Zero(size);
            constraint.stabilization(0) = -contact.distance / (h + dissipation);
            // A rigid contact closing within the step faster than `bounce_speed` leaves it at the restitution's share
            // of that speed; the free velocity is the one it hits at. The regularization `R = s W` stops the velocity
            // short of its target by `s / (1 + s)` of its change, which the target makes up for at a lone contact.
            const f64 approach = -constraint.apply(free_velocity)(0);
            if (rigid && contact.restitution > 0.0 && approach > bounce_speed && contact.distance < h * approach) {
                const f64 target =
                    (1.0 + near_rigid_scale) * contact.restitution * approach + near_rigid_scale * approach;
                constraint.stabilization(0) = std::max(constraint.stabilization(0), target);
            }
            constraint.bound = contact.friction;
            result.push_back(std::move(constraint));
        }
        // A joint's stop or dry friction acts on its one velocity coordinate, `index` in the cluster's velocity.
        const auto on_coordinate = [&](int index, f64 sign, SapConstraint &constraint) {
            for (usize body = 0; body < state.bodies.size(); ++body) {
                const BodyState &on = state.bodies[body];
                if (index >= on.velocity_start && index < on.velocity_start + on.velocitySize()) {
                    constraint.add(body, index, Eigen::MatrixXd::Constant(1, 1, sign));
                    const int at = index - on.velocity_start;
                    return inverses[body](at, at);
                }
            }
            VERNON_EXPECT(false, "a joint's coordinate lies on a body of its cluster");
            return 0.0;
        };
        for (const JointStop &stop : state.stops) {
            SapConstraint constraint;
            constraint.set = SapConstraint::Set::NonNegative;
            const f64 inverse_mass = on_coordinate(stop.index, stop.opening, constraint);
            constraint.regularization = Eigen::VectorXd::Constant(1, near_rigid_scale * inverse_mass);
            constraint.stabilization = Eigen::VectorXd::Constant(1, -stop.gap / (h + near_rigid_dissipation));
            result.push_back(std::move(constraint));
        }
        for (const auto &[index, frictionloss] : state.dry_friction) {
            SapConstraint constraint;
            constraint.set = SapConstraint::Set::Interval;
            const f64 inverse_mass = on_coordinate(index, 1.0, constraint);
            constraint.regularization = Eigen::VectorXd::Constant(1, friction_regularization * inverse_mass);
            constraint.stabilization = Eigen::VectorXd::Zero(1);
            constraint.bound = h * frictionloss;
            result.push_back(std::move(constraint));
        }
        return result;
    }

    void solve(const Cluster &cluster) {
        const ClusterState state = gather(cluster);
        const Eigen::MatrixXd dynamics = massMatrix(state, state.q);
        const std::vector<Eigen::MatrixXd> inverses = inverseMasses(state, dynamics);
        const Eigen::VectorXd accelerating = state.force - bias(state, state.q, state.v);
        Eigen::VectorXd free_velocity = state.v;
        for (usize i = 0; i < state.bodies.size(); ++i) {
            const BodyState &body = state.bodies[i];
            free_velocity.segment(body.velocity_start, body.velocitySize()).noalias() +=
                time_step_ * inverses[i] * accelerating.segment(body.velocity_start, body.velocitySize());
        }
        Eigen::VectorXd v = free_velocity;
        if (!cluster.contacts.empty() || !state.stops.empty() || !state.dry_friction.empty()) {
            v = solveSap(dynamics, free_velocity, sapConstraints(state, cluster.contacts, inverses, free_velocity));
        }
        const auto [q, next_v] = integrated(state, v);
        scatter(state, q, next_v);
    }

    /// Stops a sleeping body, written once as it falls asleep; its pose stays.
    void stop(const BodyState &body) {
        if (v_.segment(body.velocity_start, body.velocitySize()).isZero(0.0)) {
            return;
        }
        switch (body.kind) {
        case BodyKind::Rigid: {
            RigidMotion &motion = world_.write<RigidMotion>(body.entity)->get();
            motion.angular_velocity.setZero();
            motion.linear_velocity.setZero();
            return;
        }
        case BodyKind::Point:
            world_.write<PointMotion>(body.entity)->get().velocity.setZero();
            return;
        case BodyKind::Articulated:
            world_.write<Articulation>(body.entity)->get().v.setZero();
            return;
        }
    }

    Result<Unit, std::string> store() {
        for (const BodyState &body : bodies_) {
            if (body.asleep) {
                stop(body);
                continue;
            }
            const f64 still_for = isStill(body, v_) ? body.still_for + time_step_ : 0.0;
            if (auto rested = world_.set(body.entity, Rest{still_for}); rested.is_err()) {
                return rested;
            }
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
        for (const auto &[entity, force] : motor_forces_) {
            world_.write<Actuator>(entity)->get().force = force;
        }
        return Ok(unit);
    }

    SimulationAccess world_;
    f64 time_step_;
    /// Each actuator's motor force this step, written once the step succeeds.
    std::vector<std::pair<world::Entity, f64>> motor_forces_;
    std::vector<BodyState> bodies_;
    std::unordered_map<world::Entity, usize> index_;
    /// Each body's index among its cluster's bodies, by its index in `bodies_`.
    std::vector<usize> local_;
    Eigen::VectorXd q_;
    Eigen::VectorXd v_;
    Eigen::VectorXd force_;
};

} // namespace

Result<Unit, std::string> simulate(SimulationAccess world, const std::vector<ColliderContact> &contacts,
                                   f64 time_step) {
    if (!(time_step > 0.0)) {
        return Err(std::string("a simulation step must be positive"));
    }
    return Step(world, time_step).run(contacts);
}

} // namespace physics
} // namespace vernon

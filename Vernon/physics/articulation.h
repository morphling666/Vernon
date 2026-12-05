#ifndef VERNON_PHYSICS_ARTICULATION_H
#define VERNON_PHYSICS_ARTICULATION_H

#include "motor.h"
#include "physics/kinematics/link_tree.h"
#include "physics/physics_material.h"
#include "world/access.h"
#include "world/transform_hierarchy.h"

#include <cmath>
#include <memory>
#include <string>
#include <vector>

namespace vernon {
namespace physics {

/// The closed interval `[lower, upper]`.
struct Interval {
    f64 lower{0.0};
    f64 upper{0.0};

    bool finiteAndOrdered() const { return std::isfinite(lower) && std::isfinite(upper) && lower <= upper; }
};

/// The passive forces on each degree of freedom of a joint, as MuJoCo's joint attributes: viscous `damping`, dry
/// friction up to `frictionloss`, a spring of `stiffness` toward `springref`, and `armature`, the rotor inertia its
/// actuators reflect onto it.
struct JointDynamics {
    f64 damping{0.0};
    f64 frictionloss{0.0};
    f64 stiffness{0.0};
    f64 springref{0.0};
    f64 armature{0.0};
};

/// Makes its entity a joint of an articulation, named by its `world::Name`. The joint sits in the link before it, or in
/// the articulation's root for a joint out of the base; its rigid `ParentFromLocal` is its frame there at rest. The one
/// link after it is its spatial child, whose frame is the joint's frame moved by the joint's motion.
struct Joint {
    kinematics::JointParam param;
    JointDynamics dynamics;
};

/// Drives the one degree of freedom of its entity's `Joint` through a gear: the motor's length is `gear` times the
/// joint's position, and the joint feels `gear` times the motor's force. `control` is the motor's target (a force,
/// position or velocity by its control mode), clamped to `control_range` when there is one. `force` is the motor's
/// force over the last step, within its limits.
struct Actuator {
    std::string name;
    MotorAsset motor;
    f64 gear{1.0};
    Option<Interval> control_range;
    f64 control{0.0};
    f64 force{0.0};
};

/// The motor's force when its joint is at `position` moving at `velocity`: its servo's force toward its control,
/// clamped to its effort limit and its DC saturation at the motor's velocity.
f64 motorForce(const Actuator &actuator, f64 position, f64 velocity);

/// Holds a frame on one link to a frame on another, or in the articulation's root space for none (template.py
/// `Loop`): a ball's origins together, a weld's whole frames. Each frame is in its link's frame.
struct LoopConstraint {
    enum class Kind : u8 { Weld = 0, Ball = 2 };
    Kind kind{Kind::Ball};
    std::string link_a;
    Option<std::string> link_b;
    kinematics::JointPose frame_a;
    kinematics::JointPose frame_b;
    /// Near-rigid without one; MuJoCo's soft rows with one, its `impratio` unused.
    Option<SoftConstraint> softness;
};

/// MuJoCo's fixed tendon (template.py `Tendon`): the length `sum coefficient q` over one-dof joints, a spring of
/// `stiffness` toward the dead band `spring`, viscous `damping`, dry friction up to `frictionloss`, and a limit to
/// `range`, soft by `softness`.
struct FixedTendon {
    std::string name;
    std::vector<std::pair<std::string, f64>> joints;
    Option<Interval> range;
    f64 stiffness{0.0};
    Interval spring;
    f64 damping{0.0};
    f64 frictionloss{0.0};
    Option<SoftConstraint> softness;
};

/// MuJoCo's joint or tendon equality (template.py `Coupling`): `first = poly(second)` of joints' coordinates or of
/// tendons' lengths, the polynomial's coefficients a0 .. a4, and `first = a0` without a second.
struct Coupling {
    enum class Kind : u8 { Joint = 0, Tendon = 1 };
    Kind kind{Kind::Joint};
    std::string first;
    Option<std::string> second;
    std::array<f64, 5> polynomial{0.0, 1.0, 0.0, 0.0, 0.0};
    Option<SoftConstraint> softness;
};

/// The closed loops, tendons and couplings of the articulation rooted at its entity, naming links and joints by their
/// `world::Name`s and tendons by theirs.
struct ArticulationConstraints {
    std::vector<LoopConstraint> loops;
    std::vector<FixedTendon> tendons;
    std::vector<Coupling> couplings;
};

/// Makes its entity the root of an articulated body, whose links are entities below it moved by their joints. The root
/// is the model's massless base, placed in world space by a rigid transform with +z up: a model's gravity acts along
/// its base's -z. `q`, `v` and `tau` are laid out as in the model's kinematic graph; `tau` acts for one step, besides
/// the joints' passive forces and their actuators'.
struct Articulation {
    std::shared_ptr<const kinematics::LinkTree> model;
    /// Bone i's link; bone 0's is the root.
    std::vector<world::Entity> links;
    /// The joint entity moving bone i's link; null for bone 0 and for a link hanging from the root by the floating
    /// joint the model gives it.
    std::vector<world::Entity> joints;
    Eigen::VectorXd q;
    Eigen::VectorXd v;
    Eigen::VectorXd tau;
};

/// Makes `root` the root of an articulation of `links`, at rest. Each link has a `world::Name`, unique among the links,
/// and a `BodyInertia`. A link's spatial parent is either a `Joint` entity, itself below `root` or another link, or
/// `root`, from which the link hangs by a floating joint, starting where the link is placed in the root. Joint names
/// are unique and each joint moves one link. The joints' rest poses are read here; moving a joint entity later does not
/// change the model.
Result<Unit, std::string> articulate(world::World &world, world::Entity root, const std::vector<world::Entity> &links);

/// Places each link of the articulation at `root` in its joint, or in the root, under the articulation's configuration.
Result<Unit, std::string>
poseLinks(world::Access<world::Reads<const Articulation>, world::Writes<ParentFromLocal>> world, world::Entity root);

} // namespace physics
} // namespace vernon

#endif

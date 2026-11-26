#ifndef VERNON_PHYSICS_TREE_ROWS_H
#define VERNON_PHYSICS_TREE_ROWS_H

#include "physics/articulation.h"
#include "utils/result.hpp"
#include "utils/types.h"
#include "world/entity.h"

#include <Eigen/Eigen>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vernon::physics {

/// The articulation rows' constants (kernels.py, template.py), which the System holds each world file's layout to.
namespace tree {
constexpr i32 fixed = 0;
constexpr i32 revolute = 1;
constexpr i32 prismatic = 2;
constexpr i32 ball = 3;
constexpr i32 free = 4;

constexpr i32 torque = 1;
constexpr i32 position = 2;
constexpr i32 velocity = 3;

constexpr usize size_links = 0;
constexpr usize size_dofs = 1;
constexpr usize size_configs = 2;
constexpr usize size_loops = 3;
constexpr usize size_couplings = 4;
constexpr usize size_tendons = 5;
constexpr usize size_fields = 6;

constexpr usize joint_fields = 5;
constexpr usize frame_fields = 10;
constexpr usize inertia_fields = 10;
/// Per link MuJoCo's `body_invweight0`, translational then rotational (reference.py `ReferenceWeights`).
constexpr usize weight_fields = 2;

/// A soft constraint's fields: solref, then solimp; zeros for none.
constexpr usize soft_fields = 7;
constexpr usize loop_ints = 3;
constexpr usize loop_soft = 14;
constexpr usize loop_frame_fields = loop_soft + soft_fields;
constexpr usize tendon_stiffness = 1;
constexpr usize tendon_spring_low = 2;
constexpr usize tendon_spring_high = 3;
constexpr usize tendon_damping = 4;
constexpr usize tendon_frictionloss = 5;
constexpr usize tendon_limited = 6;
constexpr usize tendon_lower = 7;
constexpr usize tendon_upper = 8;
constexpr usize tendon_soft = 9;
constexpr usize tendon_weight = tendon_soft + soft_fields;
constexpr usize tendon_fields = tendon_weight + 1;
constexpr usize coupling_soft = 5;
constexpr usize coupling_weight = coupling_soft + soft_fields;
constexpr usize coupling_fields = coupling_weight + 1;

constexpr usize dof_armature = 0;
constexpr usize dof_damping = 1;
constexpr usize dof_frictionloss = 2;
constexpr usize dof_stiffness = 3;
constexpr usize dof_springref = 4;
constexpr usize dof_lower = 5;
constexpr usize dof_upper = 6;
constexpr usize dof_limited = 7;
constexpr usize dof_fields = 8;

constexpr usize act_control = 0;
constexpr usize act_gear = 1;
constexpr usize act_kp = 2;
constexpr usize act_kv = 3;
constexpr usize act_effort = 4;
constexpr usize act_saturation = 5;
constexpr usize act_velocity_limit = 6;
constexpr usize act_low = 7;
constexpr usize act_high = 8;
constexpr usize act_flags = 9;
constexpr usize act_fields = 10;
constexpr i32 act_has_range = 1;
constexpr i32 act_has_dc = 2;
} // namespace tree

/// A tier's articulation class: rows `[start, start + rows)`, each of at most `lanes` links and dofs.
struct TreeClass {
    u32 lanes{};
    u32 rows{};
    u32 start{};
};

/// A tier's articulation rows (tree_rows.py `RowLayout`): its classes, ascending in lanes, and the extents every row
/// shares.
struct TreeLayout {
    std::vector<TreeClass> classes;
    u32 links{};
    u32 dofs{};
    u32 configs{};
    u32 loops{};
    u32 couplings{};
    u32 tendons{};

    u32 rowCount() const;
};

/// What drives a bone besides the model: its joint's passive dynamics and its actuator, with the actuator's entity.
struct BoneDrive {
    JointDynamics dynamics;
    const Actuator *actuator{nullptr};
    world::Entity actuator_entity;
};

/// An articulation as one articulation row (tree_rows.py `ArticulationRows.add`): its links in depth-first order,
/// each the child of the joint into its bone, and the row's topology, parameters and controls.
///
/// The row's configuration and velocity differ from the model's only at ball and free joints. A ball joint's angular
/// velocity is along its rest frame's axes, not its moved frame's. A free joint hangs from the world at its origin, so
/// its configuration is its link's pose in the world, and its velocity is the link's angular velocity and its origin's
/// velocity along world axes, not the body-frame twist the model holds. Forces map as velocities do.
struct TreeRow {
    struct Link {
        int bone{};
        i32 type{};
        i32 config{};
        i32 dof{};
        i32 model_config{};
        i32 model_dof{};
        /// A free joint's frame in the world at rest: the root's pose times its joint's rest frame.
        kinematics::JointPose base;
        world::Entity actuator;
        f64 gear{1.0};
    };

    std::vector<Link> links;
    /// Per link its entity.
    std::vector<world::Entity> entities;
    u32 dofs{};
    u32 configs{};
    std::vector<i32> joints;
    std::vector<f64> frames;
    std::vector<i32> spans;
    std::vector<i32> dof_links;
    std::vector<f64> inertia;
    std::vector<f64> dof_parameters;
    std::vector<f64> actuators;
    /// Per dof its actuator's control.
    std::vector<f64> command;
    /// Per link its reference weights (`tree::weight_fields`).
    std::vector<f64> weights;
    /// Per loop its kind and links (`tree::loop_ints`, the world -1) and its frames and soft constraint
    /// (`tree::loop_frame_fields`, frames in the world for the world's side).
    std::vector<i32> loops;
    std::vector<f64> loop_frames;
    /// Per coupling the dof coefficients of its first side, then of its second (`2 dofs`), and its fields
    /// (`tree::coupling_fields`); per tendon its coefficient per dof and its fields (`tree::tendon_fields`).
    std::vector<f64> couplings;
    std::vector<f64> coupling_fields;
    std::vector<f64> tendons;
    std::vector<f64> tendon_fields;

    u32 linkCount() const { return static_cast<u32>(links.size()); }
    u32 loopCount() const { return static_cast<u32>(loops.size() / tree::loop_ints); }
    u32 couplingCount() const { return static_cast<u32>(coupling_fields.size() / tree::coupling_fields); }
    u32 tendonCount() const { return static_cast<u32>(tendon_fields.size() / tree::tendon_fields); }
    /// The widest class extent the row needs.
    u32 width() const { return std::max(linkCount(), dofs); }

    /// The row's configuration and velocity for the model's `q` and `v`.
    std::pair<std::vector<f64>, std::vector<f64>> state(const Eigen::VectorXd &q, const Eigen::VectorXd &v) const;
    /// The row's generalized forces for the model's `tau` at its configuration `q`.
    std::vector<f64> forces(const Eigen::VectorXd &q, const Eigen::VectorXd &tau) const;
    /// The model's configuration and velocity for the row's `q` and `v`; `model_q` sizes them.
    std::pair<Eigen::VectorXd, Eigen::VectorXd> modelState(const std::vector<f64> &q, const std::vector<f64> &v,
                                                           const Eigen::VectorXd &model_q) const;
};

/// The articulation at a root as a row: `drives` by bone, `base` the root's pose in the world, and its `constraints`
/// when it has any. Fails for a joint the rows have no type for (a planar joint), a floating joint below a link, an
/// actuator on a joint of other than one degree of freedom, a constraint naming no link, joint or tendon of it, or a
/// mass matrix singular at the reference configuration.
Result<TreeRow, std::string> buildTreeRow(const Articulation &articulation, const std::vector<BoneDrive> &drives,
                                          const kinematics::JointPose &base,
                                          const ArticulationConstraints *constraints = nullptr);

/// Which articulation holds each row of a tier's layout. An articulation takes the lowest free row of the smallest
/// class it fits, else of the next larger one, and keeps it while it lives and fits it, so its proxies' link column
/// stays valid between steps.
class TreeRows {
public:
    explicit TreeRows(TreeLayout layout);

    const TreeLayout &layout() const { return layout_; }
    /// Per row its articulation's root; null for a free row.
    const std::vector<world::Entity> &owners() const { return owners_; }
    Option<u32> row(world::Entity root) const;

    /// Frees the rows of roots not in `wanted` (root, width) or wider than their class, then gives each root without a
    /// row one. Fails, changing nothing, when one finds none.
    Result<Unit, std::string> assign(const std::vector<std::pair<world::Entity, u32>> &wanted);
    bool fits(const std::vector<std::pair<world::Entity, u32>> &wanted) const;

    /// Every row is free or held by the one root mapped to it, and each root's row lies in a class at least its width.
    Result<Unit, std::string> validate() const;

private:
    usize classOf(u32 row) const;

    TreeLayout layout_;
    std::vector<world::Entity> owners_;
    std::unordered_map<world::Entity, u32> rows_;
    std::unordered_map<world::Entity, u32> widths_;
};

} // namespace vernon::physics

#endif

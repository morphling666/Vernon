#ifndef VERNON_SKELETON_H
#define VERNON_SKELETON_H

#include "physics_engine/kinematics/kinematic_graph.h"
#include "scene/transform_hierarchy.h"
#include "world/access.h"

#include <string>
#include <unordered_map>
#include <vector>

namespace vernon {

namespace physics {
struct JacobianIkEffector;
struct JacobianIkQPOptions;
} // namespace physics

/// The joints of a skinned hierarchy as a kinematic graph: a non-root joint is a spherical joint in its parent joint's
/// space, and the root a floating joint in world space. Joints are entities whose `ParentFromLocal` the animation and
/// IK write.
class Skeleton {
public:
    using Pose = world::Access<world::Reads<const ParentFromLocal, const WorldFromLocal>>;
    using Posing = world::Access<world::Reads<const WorldFromLocal>, world::Writes<ParentFromLocal>>;

    struct Joint {
        std::string name;
        world::Entity entity;
        /// Index into the joints `build` takes, whose entity must be above this joint's entity; none for the root. The
        /// spaces between them, such as a joint's origin, are kept when the joint moves.
        Option<usize> parent;
    };

    Skeleton();

    /// `joints` lists parents first. Their current placement is the rest pose.
    Result<Unit, std::string> build(Pose world, const std::vector<Joint> &joints);

    /// Joint ids run from 1 to `jointCount()`.
    int jointCount() const;
    /// -1 for a name no joint has.
    int getJointId(const std::string &name) const;
    const std::string &jointName(int index) const;

    physics::kinematics::KinematicGraph &kinematicGraph() { return kinematic_graph_; }
    const physics::kinematics::KinematicGraph &kinematicGraph() const { return kinematic_graph_; }

    /// None for an id naming no joint.
    world::Entity getJoint(int joint_index) const;

    /// Moves the joints toward `effectors` from their current pose.
    bool solveIK(Posing world, const std::vector<physics::JacobianIkEffector> &effectors,
                 const physics::JacobianIkQPOptions &options);

private:
    /// Joint-space `q` aligned with the Featherstone body-frame convention: relative rotation R_rel = R_rest R_q, and
    /// floating translation p = p_rest + R_rest t.
    Eigen::VectorXd extractConfiguration(Pose world) const;

    physics::kinematics::KinematicGraph kinematic_graph_;
    // By joint id; entry 0 names no joint.
    std::vector<world::Entity> joints_;
    std::vector<physics::kinematics::JointPose> rest_;
};

/// Resolves joint names between different hierarchies (for retargeting),
/// supporting exact match, prefix stripping, and explicit remapping.
class JointNameResolver {
public:
    /// Resolve a source joint name to an index in the target hierarchy.
    /// Returns -1 if no match is found.
    /// Priority: explicit remap -> exact match -> prefix-stripped match.
    int resolve(const std::string &source_name, const Skeleton &skeleton) const;

    void addRemap(const std::string &from, const std::string &target_name);
    void addPrefixStrip(const std::string &prefix);

private:
    std::string stripPrefixes(const std::string &name) const;

    std::unordered_map<std::string, std::string> remap_table_;
    std::vector<std::string> strip_prefixes_;
};

} // namespace vernon

#endif

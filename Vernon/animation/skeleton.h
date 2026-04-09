#ifndef VERNON_SKELETON_H
#define VERNON_SKELETON_H

#include "geometry/surface_mesh/skin.h"
#include "physics_engine/kinematics/kinematic_graph.h"
#include <unordered_set>
#include <vector>

namespace vernon {
namespace physics {

struct JacobianIkEffector;
struct JacobianIkQPOptions;
} // namespace physics

class Skeleton {
public:
    Skeleton();

    void build(const std::unordered_map<Object *, Object *> &parent_map,
               const std::unordered_map<Object *, std::unordered_set<SkinComponent *>> &skins);

    int jointCount() const;
    int getJointId(const std::string &name) const;
    const std::string &jointName(int index) const;

    physics::kinematics::KinematicGraph &kinematicGraph() { return kinematic_graph_; }
    const physics::kinematics::KinematicGraph &kinematicGraph() const { return kinematic_graph_; }

    utils::Transform3f *getJoint(int joint_index) const;
    const std::unordered_set<SkinComponent *> &skinsForJoint(int joint_index) const;

    bool solveIK(const std::vector<physics::JacobianIkEffector> &effectors,
                 const physics::JacobianIkQPOptions &options);

private:
    /// Joint-space \c q aligned with Featherstone body-frame convention: relative rotation
    /// \(R_{\mathrm{rel}} = R_{\mathrm{rest}} R_q\) (and floating translation \(p = p_{\mathrm{rest}} +
    /// R_{\mathrm{rest}} t\)).
    Eigen::VectorXd extractConfiguration() const;
    /// Re-upload GPU bone matrices for every skin bound to this skeleton (after joint transforms change).
    void publishSkinJointsUpdate();

    physics::kinematics::KinematicGraph kinematic_graph_;
    std::vector<std::pair<std::string, std::string>> deferred_joints_;
    // {joint_index, skins}
    std::unordered_map<i32, std::unordered_set<SkinComponent *>> skins_;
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

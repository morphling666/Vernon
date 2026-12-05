#include "skeleton.h"

#include "physics/kinematics/jacobian_ik.h"

using namespace vernon::physics::kinematics;

namespace vernon {
namespace {

using world::Entity;
using Pose = Skeleton::Pose;

/// The translation and rotation of a transform, without its scale.
JointPose rigidPart(const SpaceTransform &transform) {
    const auto channels = utils::nearestVectorScale(transform).expect("a joint's transform is invertible");
    return JointPose::from(channels.rotation(), channels.translation()).expect("a joint's origin is finite");
}

/// Maps `space` to the space of `ancestor`, through the spaces between them; none when `ancestor` is not above it.
Option<SpaceTransform> spaceIn(const Pose &world, Entity ancestor, Entity space) {
    SpaceTransform transform = utils::RigidTransform<f64, 3>{};
    while (space != ancestor) {
        const auto local = space.valid() ? world.get<ParentFromLocal>(space) : none;
        if (!local) {
            return none;
        }
        transform = utils::compose(local->get().transform, transform);
        space = local->get().parent;
    }
    return transform;
}

/// Maps the joint's space to its parent joint's, or to world space for a root (no parent joint).
SpaceTransform jointTransform(const Pose &world, Entity joint, Entity parent_joint) {
    const ParentFromLocal &local = world.get<ParentFromLocal>(joint)->get();
    if (parent_joint.valid()) {
        return utils::compose(*spaceIn(world, parent_joint, local.parent), local.transform);
    }
    if (!local.parent.valid()) {
        return local.transform;
    }
    return utils::compose(world.get<WorldFromLocal>(local.parent)->get().transform, local.transform);
}

JointPose jointPose(const Pose &world, Entity joint, Entity parent_joint) {
    return rigidPart(jointTransform(world, joint, parent_joint));
}

void writeQuaternion(Eigen::VectorXd &config, int index, const Eigen::Matrix3d &rotation) {
    Eigen::Quaterniond quat(rotation);
    quat.normalize();
    if (quat.w() < 0.0) {
        quat.coeffs() *= -1.0;
    }
    config(index) = quat.w();
    config(index + 1) = quat.x();
    config(index + 2) = quat.y();
    config(index + 3) = quat.z();
}

} // namespace

Skeleton::Skeleton() {
    // bone 0
    kinematic_graph_.addBone("world");
}

Result<Unit, std::string> Skeleton::build(Pose world, const std::vector<Joint> &joints) {
    for (const Joint &joint : joints) {
        const auto local = world.get<ParentFromLocal>(joint.entity);
        if (!local) {
            return Err("skeleton joint '" + joint.name + "' is not placed");
        }
        if (joint.parent && !spaceIn(world, joints[*joint.parent].entity, local->get().parent)) {
            return Err("skeleton joint '" + joint.name + "' is not under its parent joint");
        }
        if (!joint.parent && local->get().parent.valid() && !world.get<WorldFromLocal>(local->get().parent)) {
            return Err("skeleton root '" + joint.name + "' sits in an unplaced space");
        }
    }
    for (const Joint &joint : joints) {
        kinematic_graph_.addBone(joint.name);
    }
    for (const Joint &joint : joints) {
        const JointPose rest = jointPose(world, joint.entity, joint.parent ? joints[*joint.parent].entity : Entity{});
        if (joint.parent) {
            kinematic_graph_.addJoint(joint.name, joints[*joint.parent].name, joint.name, SphericalJointParam{}, rest);
        } else {
            kinematic_graph_.addJoint(joint.name, "world", joint.name, FloatingJointParam{}, rest);
        }
    }
    if (auto finalized = kinematic_graph_.finalize(); finalized.is_err()) {
        return finalized;
    }
    joints_.assign(kinematic_graph_.boneCount(), Entity{});
    for (const Joint &joint : joints) {
        joints_[kinematic_graph_.getJointId(joint.name)] = joint.entity;
    }
    rest_ = kinematic_graph_.localPoses(kinematic_graph_.restConfiguration());
    return Ok(unit);
}

int Skeleton::jointCount() const { return kinematic_graph_.jointCount(); }

int Skeleton::getJointId(const std::string &name) const { return kinematic_graph_.getJointId(name); }

const std::string &Skeleton::jointName(int index) const { return kinematic_graph_.jointName(index); }

Entity Skeleton::getJoint(int joint_index) const {
    return joint_index > 0 && joint_index < static_cast<int>(joints_.size()) ? joints_[joint_index] : Entity{};
}

Eigen::VectorXd Skeleton::extractConfiguration(Pose world) const {
    const KinematicGraph &kg = kinematic_graph_;
    Eigen::VectorXd config = kg.restConfiguration();
    for (int j_id = 1; j_id < kg.boneCount(); ++j_id) {
        const JointParam *jp = kg.getJointParamById(j_id);
        if (jp == nullptr) {
            continue;
        }
        const JointPose current = jointPose(world, joints_[j_id], joints_[kg.parentBone(j_id)]);
        const Eigen::Matrix3d rest_rotation = rest_[j_id].rotation().matrix();
        // Featherstone body-frame: R_rel = R_rest * R_q, so R_q = R_rest^T * R_curr.
        const Eigen::Matrix3d joint_rotation = rest_rotation.transpose() * current.rotation().matrix();
        const int config_idx = kg.stateOffset(j_id).first;
        switch (jp->type()) {
        case JointParamType::Spherical:
            writeQuaternion(config, config_idx, joint_rotation);
            break;
        case JointParamType::Floating:
            // p_rel = p_rest + R_rest * t_cfg, so t_cfg = R_rest^T * (p_curr - p_rest).
            writeQuaternion(config, config_idx, joint_rotation);
            config.segment<3>(config_idx + 4) =
                rest_rotation.transpose() * (current.translation() - rest_[j_id].translation());
            break;
        default:
            break;
        }
    }
    return config;
}

bool Skeleton::solveIK(Posing world, const std::vector<physics::JacobianIkEffector> &effectors,
                       const physics::JacobianIkQPOptions &options) {
    Eigen::VectorXd config = extractConfiguration(world);
    const bool ok = physics::solveJacobianPositionIkQP(kinematic_graph_, effectors, config, options);
    const std::vector<JointPose> poses = kinematic_graph_.localPoses(config);
    for (int j_id = 1; j_id < kinematic_graph_.boneCount(); ++j_id) {
        const Entity parent_joint = joints_[kinematic_graph_.parentBone(j_id)];
        const SpaceTransform current = jointTransform(world, joints_[j_id], parent_joint);
        // What the transform has beyond its pose, such as a root's scale from the spaces above it, stays.
        const SpaceTransform beyond_pose = utils::compose(SpaceTransform(rigidPart(current).inverse()), current);
        SpaceTransform placed = utils::compose(SpaceTransform(poses[j_id]), beyond_pose);
        ParentFromLocal local = world.get<ParentFromLocal>(joints_[j_id])->get();
        if (parent_joint.valid()) {
            placed = utils::compose(utils::inverse(*spaceIn(world, parent_joint, local.parent)), placed);
        } else if (local.parent.valid()) {
            placed = utils::compose(utils::inverse(world.get<WorldFromLocal>(local.parent)->get().transform), placed);
        }
        local.transform = std::move(placed);
        world.set(joints_[j_id], std::move(local)).expect("a skeleton joint is alive");
    }
    return ok;
}

// --- JointNameResolver ---

int JointNameResolver::resolve(const std::string &source_name, const Skeleton &skeleton) const {
    // 1. Explicit remap (highest priority)
    auto remap_it = remap_table_.find(source_name);
    if (remap_it != remap_table_.end()) {
        int idx = skeleton.getJointId(remap_it->second);
        if (idx >= 0) {
            return idx;
        }
    }

    // 2. Exact match
    int idx = skeleton.getJointId(source_name);
    if (idx >= 0) {
        return idx;
    }

    // 3. Prefix-stripped match on the source name
    std::string stripped_source = stripPrefixes(source_name);
    if (stripped_source != source_name) {
        idx = skeleton.getJointId(stripped_source);
        if (idx >= 0) {
            return idx;
        }
    }

    // 4. Try stripping prefixes on each target joint and compare
    for (int joint = 1; joint <= skeleton.jointCount(); ++joint) {
        std::string stripped_target = stripPrefixes(skeleton.jointName(joint));
        if (stripped_target == stripped_source) {
            return joint;
        }
    }

    return -1;
}

void JointNameResolver::addRemap(const std::string &from, const std::string &target_name) {
    remap_table_[from] = target_name;
}

void JointNameResolver::addPrefixStrip(const std::string &prefix) { strip_prefixes_.push_back(prefix); }

std::string JointNameResolver::stripPrefixes(const std::string &name) const {
    std::string result = name;
    for (const auto &prefix : strip_prefixes_) {
        if (result.size() > prefix.size() && result.compare(0, prefix.size(), prefix) == 0) {
            result = result.substr(prefix.size());
        }
    }
    return result;
}

} // namespace vernon

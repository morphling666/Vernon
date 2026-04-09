#include "skeleton.h"
#include "physics_engine/jacobian_ik_qp.h"
#include "scene/object.h"

using namespace vernon::physics::kinematics;

namespace {

Eigen::Matrix4f parentWorldTransform(const vernon::physics::kinematics::KinematicGraph &kg, int child_bone_id,
                                     bool use_rest_pose) {
    const int parent_bone = kg.parentBone(child_bone_id);
    if (parent_bone > 0) {
        vernon::Object *parent = kg.getJointById(parent_bone);
        if (parent != nullptr) {
            return use_rest_pose ? parent->restFrame().getWorldTransform() : parent->getWorldTransform();
        }
    } else {
        vernon::Object *world = kg.getBoneById(0);
        if (world != nullptr) {
            return use_rest_pose ? world->restFrame().getWorldTransform() : world->getWorldTransform();
        }
    }
    return Eigen::Matrix4f::Identity();
}

/// \(T_{\mathrm{parent}}^{-1} T_{\mathrm{child}}\) in world: live pose or bind (\a use_rest_pose).
Eigen::Matrix4f parentToChildTransform(const vernon::physics::kinematics::KinematicGraph &kg, int j_id,
                                       bool use_rest_pose) {
    vernon::Object *child = kg.getJointById(j_id);
    if (child == nullptr) {
        return Eigen::Matrix4f::Identity();
    }
    const Eigen::Matrix4f Tp_w = parentWorldTransform(kg, j_id, use_rest_pose);
    const Eigen::Matrix4f Tc_w = use_rest_pose ? child->restFrame().getWorldTransform() : child->getWorldTransform();
    return Tp_w.inverse() * Tc_w;
}

/// Nearest rotation matrix (SO(3)) to \a m; strips non-uniform scale from Transform::getRelativeTransform()'s 3×3.
Eigen::Matrix3f nearestRotation3f(const Eigen::Matrix3f &m) {
    Eigen::JacobiSVD<Eigen::Matrix3f> svd(m, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3f R = svd.matrixU() * svd.matrixV().transpose();
    if (R.determinant() < 0.f) {
        Eigen::Matrix3f U = svd.matrixU();
        U.col(2) *= -1.f;
        R = U * svd.matrixV().transpose();
    }
    return R;
}

} // namespace

namespace vernon {

Skeleton::Skeleton() {
    // bone 0
    kinematic_graph_.addBone("world");
}

void Skeleton::build(const std::unordered_map<Object *, Object *> &parent_map,
                     const std::unordered_map<Object *, std::unordered_set<SkinComponent *>> &skins) {
    for (auto &[child, parent] : parent_map) {
        kinematic_graph_.addBone(child->name());
        if (parent != nullptr) {
            // child joint is spherical joint
            kinematic_graph_.addJoint(parent->name(), child->name(), std::make_unique<SphericalJointParam>(), child);
        } else {
            // root joint is floating joint
            kinematic_graph_.addJoint("world", child->name(), std::make_unique<FloatingJointParam>(), child);
        }
        child->setRestFrame(child->frame(), true);
    }
    kinematic_graph_.finalize();
    for (auto &[joint, skin] : skins) {
        int joint_index = kinematic_graph_.getJointId(joint->name());
        skins_[joint_index].insert(skin.begin(), skin.end());
    }
}

int Skeleton::jointCount() const { return kinematic_graph_.jointCount(); }

int Skeleton::getJointId(const std::string &name) const { return kinematic_graph_.getJointId(name); }

const std::string &Skeleton::jointName(int index) const { return kinematic_graph_.jointName(index); }

utils::Transform3f *Skeleton::getJoint(int joint_index) const { return kinematic_graph_.getJointById(joint_index); }

const std::unordered_set<SkinComponent *> &Skeleton::skinsForJoint(int joint_index) const {
    return skins_.at(joint_index);
}

Eigen::VectorXd Skeleton::extractConfiguration() const {
    const physics::kinematics::KinematicGraph &kg = kinematic_graph_;
    Eigen::VectorXd config = Eigen::VectorXd::Zero(kg.configLength());
    const int bone_num = kg.boneCount();
    for (int j_id = 1; j_id < bone_num; ++j_id) {
        Object *child = kg.getJointById(j_id);
        if (child == nullptr) {
            continue;
        }
        // Joint-space delta uses parent→child frame: same convention as skinning / robot tree.
        const Eigen::Matrix4f T_pc_curr = parentToChildTransform(kg, j_id, false);
        const Eigen::Matrix4f T_pc_rest = parentToChildTransform(kg, j_id, true);
        // getRelativeTransform() is Trans*Rot*Scale; the 3×3 block is R·diag(s), not a rotation. Using it inside
        // T_rest^{-1}·T_curr poisons the quaternion; orthonormalize each side then build joint delta in SE(3).
        const Eigen::Matrix3f R_curr = nearestRotation3f(T_pc_curr.block<3, 3>(0, 0));
        const Eigen::Matrix3f R_rest = nearestRotation3f(T_pc_rest.block<3, 3>(0, 0));
        // Featherstone body-frame: R_rel = R_rest * R_q ⇒ R_q = R_rest^T * R_curr.
        const Eigen::Matrix3f R_joint = R_rest.transpose() * R_curr;
        const Eigen::Vector3f p_curr = T_pc_curr.block<3, 1>(0, 3);
        const Eigen::Vector3f p_rest = T_pc_rest.block<3, 1>(0, 3);

        const JointParam *jp = kg.getJointParamById(j_id);
        if (jp == nullptr) {
            continue;
        }
        const int config_idx = kg.stateOffset(j_id).first;
        switch (jp->type()) {
        case JointParamType::Spherical: {
            Eigen::Quaternionf quat(R_joint);
            quat.normalize();
            if (quat.w() < 0.f) {
                quat.coeffs() *= -1.f;
            }
            config(config_idx) = static_cast<double>(quat.w());
            config(config_idx + 1) = static_cast<double>(quat.x());
            config(config_idx + 2) = static_cast<double>(quat.y());
            config(config_idx + 3) = static_cast<double>(quat.z());
            break;
        }
        case JointParamType::Floating: {
            // Featherstone body-frame: R_rel = R_rest * R_q,
            // p_rel = p_rest + R_rest * t_cfg  ⇒  t_cfg = R_rest^T * (p_curr - p_rest).
            Eigen::Quaternionf quat(R_joint);
            quat.normalize();
            if (quat.w() < 0.f) {
                quat.coeffs() *= -1.f;
            }
            const Eigen::Vector3f t_cfg = R_rest.transpose() * (p_curr - p_rest);
            config(config_idx) = static_cast<double>(quat.w());
            config(config_idx + 1) = static_cast<double>(quat.x());
            config(config_idx + 2) = static_cast<double>(quat.y());
            config(config_idx + 3) = static_cast<double>(quat.z());
            config.segment<3>(config_idx + 4) = t_cfg.cast<double>();
            break;
        }
        default:
            break;
        }
    }
    return config;
}

void Skeleton::publishSkinJointsUpdate() {
    std::unordered_set<SkinComponent *> seen;
    for (const auto &entry : skins_) {
        for (SkinComponent *skin : entry.second) {
            if (skin != nullptr && seen.insert(skin).second) {
                skin->publish(SkinJointsUpdate{});
            }
        }
    }
}

bool Skeleton::solveIK(const std::vector<physics::JacobianIkEffector> &effectors,
                       const physics::JacobianIkQPOptions &options) {
    Eigen::VectorXd config = extractConfiguration();
    const bool ok = physics::solveJacobianPositionIkQP(kinematic_graph_, effectors, config, options);
    publishSkinJointsUpdate();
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
    for (int joint = 0; joint < skeleton.jointCount(); ++joint) {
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

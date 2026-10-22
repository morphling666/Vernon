#include "skeleton.h"
#include "geometry/algorithm/quick_hull.h"
#include "logger/logger.h"
#include "scene/component/mesh_component.h"
#include <memory>

namespace vernon {
namespace physics {
namespace kinematics {
namespace {

JointPose relativePose(const utils::Transform3f &transform) {
    const auto rotation = utils::Rotation<f64, 3>::nearest(transform.relativeAxis().cast<f64>())
                              .expect("a joint's relative axes are a rotation");
    return JointPose::from(rotation, transform.relativeOrigin().cast<f64>()).expect("a joint's origin is finite");
}

} // namespace

Skeleton::Skeleton() {}

void Skeleton::addLink(const std::shared_ptr<Link> &link) {
    kinematic_graph_.addBone(link->name(), link->relativeOrigin().cast<f64>());
    links_[link->name()] = link;
}

void Skeleton::addJoint(const std::shared_ptr<Joint> &joint) {
    kinematic_graph_.addJoint(joint->name(), joint->parentLinkName(), joint->childLinkName(), joint->createJointParam(),
                              relativePose(*joint));
    joints_[joint->name()] = joint;
}

void Skeleton::pose(const Eigen::VectorXd &q) {
    const std::vector<JointPose> poses = kinematic_graph_.localPoses(q);
    for (int joint_id = 1; joint_id < kinematic_graph_.boneCount(); ++joint_id) {
        const JointPose &pose = poses[joint_id];
        getJointById(joint_id)->setRelativeFrame(pose.translation().cast<f32>(), pose.linear().cast<f32>());
    }
}

void Skeleton::addActuator(const std::shared_ptr<Actuator> &actuator) { actuators_[actuator->name()] = actuator; }

Joint *Skeleton::getJointByName(const std::string &name) {
    auto iter = joints_.find(name);
    if (iter != joints_.end())
        return iter->second.get();
    return nullptr;
}

Joint *Skeleton::getJointById(int id) {
    auto iter = joints_.find(kinematic_graph_.jointName(id));
    return iter != joints_.end() ? iter->second.get() : nullptr;
}

Link *Skeleton::getLinkByName(const std::string &name) {
    auto iter = links_.find(name);
    if (iter != links_.end())
        return iter->second.get();
    return nullptr;
}

Link *Skeleton::getLinkById(int id) {
    auto iter = links_.find(kinematic_graph_.boneName(id));
    return iter != links_.end() ? iter->second.get() : nullptr;
}

const Joint *Skeleton::getJointByName(const std::string &name) const {
    auto iter = joints_.find(name);
    if (iter != joints_.end())
        return iter->second.get();
    return nullptr;
}

const Joint *Skeleton::getJointById(int id) const {
    auto iter = joints_.find(kinematic_graph_.jointName(id));
    return iter != joints_.end() ? iter->second.get() : nullptr;
}

const Link *Skeleton::getLinkByName(const std::string &name) const {
    auto iter = links_.find(name);
    if (iter != links_.end())
        return iter->second.get();
    return nullptr;
}

const Link *Skeleton::getLinkById(int id) const {
    auto iter = links_.find(kinematic_graph_.boneName(id));
    return iter != links_.end() ? iter->second.get() : nullptr;
}

void Skeleton::finalize() {
    // Create world base link if not present
    if (links_.find("world") == links_.end()) {
        links_["world"] = std::make_shared<Link>("world");
        links_["world"]->setMass(0);
        links_["world"]->setInertia(Eigen::Matrix3d::Zero());
        kinematic_graph_.addBone("world");
    }

    // Add floating joints for root links
    std::string base_link = "world";
    int idx = 0;
    auto &graph = kinematic_graph_.connectGraph();
    for (const auto &node : graph.nodes()) {
        if (!node.second->in_degree) {
            std::string root_name = node.second->identifier;
            if (root_name != base_link) {
                std::string base_joint = "world_base_joint_" + std::to_string(idx);
                joints_[base_joint] = std::make_shared<FloatingJoint>(base_joint);
                joints_[base_joint]->setChildParentLink(root_name, base_link);
                kinematic_graph_.addJoint(base_joint, base_link, root_name, std::make_unique<FloatingJointParam>(),
                                          relativePose(*joints_[base_joint]));
                ++idx;
            }
        }
    }

    kinematic_graph_.finalize();
    // Sync IDs assigned by KinematicGraph numbering to Skeleton-owned objects.
    int link_count = kinematic_graph_.boneCount();
    for (int i = 0; i < link_count; ++i) {
        auto lit = links_.find(kinematic_graph_.boneName(i));
        if (lit != links_.end()) {
            lit->second->link_id = i;
        }
    }

    int joint_count = kinematic_graph_.jointCount();
    for (int i = 1; i <= joint_count; ++i) {
        auto jit = joints_.find(kinematic_graph_.jointName(i));
        if (jit != joints_.end()) {
            jit->second->joint_id = i;
        }
    }
    // [1, NB) are joints, [NB, NJ) are constraint joints
    for (int joint_id = 1; joint_id < link_count; ++joint_id) {
        Joint *joint = getJointById(joint_id);
        std::string parent_name = joint->parentLinkName();
        std::string child_name = joint->childLinkName();
        utils::println("parent link={}, child link={}", parent_name, child_name);

        // add child links and geometry
        links_[child_name]->setTransformParent(joint);
        // joint->addChild(links[child_name].get());
        links_[child_name]->geometries().visit([joint](auto &&geo) { geo->setTransformParent(joint); });
        links_[child_name]->colliders().visit([joint](auto &&cld) { cld->setTransformParent(joint); });

        // add child joints
        for (const auto &succ : graph.succ(child_name)) {
            std::shared_ptr<Joint> &child_joint = joints_[graph.edge(child_name, succ.first)->attr];
            child_joint->setTransformParent(joint);
        }
        joint->setRestFrame(joint->frame());
    }

    for (auto it = links_.begin(); it != links_.end(); ++it) {
        std::shared_ptr<Link> &link = it->second;
        link->setRestFrame(link->frame());
        VLogging.getLogger("link").VWarning("link name={}, origin={},axis_x={},axis_y={},axis_z={}", link->name(),
                                            link->worldOrigin(), link->worldAxis(utils::AXIS_X),
                                            link->worldAxis(utils::AXIS_Y), link->worldAxis(utils::AXIS_Z));
        link->geometries().visit([](auto &&geo) {
            VLogging.getLogger("link").VWarning("geometry name={} origin={},axis_x={},axis_y={},axis_z={}", geo->name(),
                                                geo->worldOrigin(), geo->worldAxis(utils::AXIS_X),
                                                geo->worldAxis(utils::AXIS_Y), geo->worldAxis(utils::AXIS_Z));
            // VLogging.getLogger("link").VWarning("world rotation={}, center={}", geo->frame().getWorldRotation(),
            //                                     geo->center());
        });
        link->colliders().visit([](auto &&cld) {
            cld->setRestFrame(cld->frame(), true);
            VLogging.getLogger("link").VWarning("collider name={} origin={},axis_x={},axis_y={},axis_z={}",
                                                cld->getCollider()->name(), cld->worldOrigin(),
                                                cld->worldAxis(utils::AXIS_X), cld->worldAxis(utils::AXIS_Y),
                                                cld->worldAxis(utils::AXIS_Z));
        });
    }

    VLogging.getLogger("Skeleton")
        .VDebug("Skeleton finalized: DOF={}, configLength={}", degreeOfFreedom(), configLength());
}

} // namespace kinematics
} // namespace physics
} // namespace vernon

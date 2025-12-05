#include "skeleton.h"
#include "geometry/algorithm/quick_hull.h"
#include "logger/logger.h"
#include "scene/component/mesh_component.h"
#include <memory>

namespace vernon {
namespace physics {
namespace kinematics {

Skeleton::Skeleton() {}

void Skeleton::addLink(const std::shared_ptr<Link> &link) {
    // new connect graph
    connect_graph_.addNode(link->name());
    links_[link->name()] = link;
    if (link->colliders().empty()) {
        // Optional: generate a convex collider
        int index = 0;
        link->geometries().visit([&](auto &&geo) {
            if (auto *comp = dynamic_cast<DeformableMeshComponent *>(geo)) {
                // geometry::QuickHull quick_hull(*comp->getMesh());
                // auto convex = std::make_shared<geometry::DeformableMesh>();
                // quick_hull >> *convex;
                // convex->name() = utils::format("{}_collider_{}", link->name(), index);
                // link->addColliderComponent<ConvexHull>(convex_hull);
                ++index;
            }
        });
    }
}

void Skeleton::addJoint(const std::shared_ptr<Joint> &joint) {
    // new connect graph
    if (connect_graph_.node(joint->childLinkName())->in_degree >= 1) {
        // graph has circle
        chord_joints_.insert(connect_graph_.edge(joint->parentLinkName(), joint->childLinkName())->attr);
    } else {
        connect_graph_.addEdge(joint->parentLinkName(), joint->childLinkName(), joint->name());
    }
    joints_[joint->name()] = joint;
}

void Skeleton::addActuator(const std::shared_ptr<Actuator> &actuator) { actuators_[actuator->name()] = actuator; }

Joint *Skeleton::getJointByName(const std::string &name) {
    auto iter = joints_.find(name);
    if (iter != joints_.end()) {
        return iter->second.get();
    }
    return nullptr;
}

Joint *Skeleton::getJointById(int id) {
    auto iter = joint_index.find(id);
    if (iter != joint_index.end()) {
        return joints_[joint_index[id]].get();
    }
    return nullptr;
}

Link *Skeleton::getLinkByName(const std::string &name) {
    auto iter = links_.find(name);
    if (iter != links_.end()) {
        return iter->second.get();
    }
    return nullptr;
}

Link *Skeleton::getLinkById(int id) {
    auto iter = link_index.find(id);
    if (iter != link_index.end()) {
        return links_[link_index[id]].get();
    }
    return nullptr;
}

const Joint *Skeleton::getJointByName(const std::string &name) const {
    auto iter = joints_.find(name);
    if (iter != joints_.end()) {
        return iter->second.get();
    }
    return nullptr;
}

const Joint *Skeleton::getJointById(int id) const {
    auto iter = joint_index.find(id);
    if (iter != joint_index.end()) {
        return joints_.at(joint_index.at(id)).get();
    }
    return nullptr;
}

const Link *Skeleton::getLinkByName(const std::string &name) const {
    auto iter = links_.find(name);
    if (iter != links_.end()) {
        return iter->second.get();
    }
    return nullptr;
}

const Link *Skeleton::getLinkById(int id) const {
    auto iter = link_index.find(id);
    if (iter != link_index.end()) {
        return links_.at(link_index.at(id)).get();
    }
    return nullptr;
}

void Skeleton::numbering() {
    int link_idx = 0;
    connect_graph_.DFS("world", [&](utils::GraphNode<std::string> *node) {
        links_[node->identifier]->link_id = link_idx++;
        link_index[link_idx - 1] = node->identifier;
        utils::println("node name={}, id={}", node->identifier, link_idx - 1);
        if (connect_graph_.node(node->identifier)->in_degree) {
            const std::string &j_name =
                connect_graph_.edge(connect_graph_.pred(node->identifier).begin()->first, node->identifier)->attr;
            joints_[j_name]->joint_id = links_[node->identifier]->link_id;
            joint_index[links_[node->identifier]->link_id] = j_name;
        }
    });
    // update chord joint (lead to close-loop)
    int j_id = links_.size();
    for (auto &chord : chord_joints_) {
        joints_[chord]->joint_id = j_id++;
        joint_index[joints_[chord]->joint_id] = chord;
    }
    // update parent-children relation
    for (auto &node : connect_graph_.nodes()) {
        int link_id = links_[node.second->identifier]->link_id;
        for (auto &succ_node : connect_graph_.succ(node.first))
            children_links[link_id].emplace_back(links_[succ_node.first]->link_id);
        for (auto &pred_node : connect_graph_.pred(node.first))
            parent_link[link_id] = links_[pred_node.first]->link_id;
    }
    // update joint succ/pred link info
    for (auto it = joints_.begin(); it != joints_.end(); ++it) {
        pred_link_of_joint[it->second->joint_id] = links_[it->second->parentLinkName()]->link_id;
        succ_link_of_joint[it->second->joint_id] = links_[it->second->childLinkName()]->link_id;
    }
    // update link path to root
    for (auto it = links_.begin(); it != links_.end(); ++it) {
        std::string cur_name = it->first;
        while (connect_graph_.node(cur_name)->in_degree) {
            path_joints[it->second->link_id].emplace_back(links_[cur_name]->link_id);
            cur_name = connect_graph_.pred(cur_name).begin()->second->identifier;
        }
    }
}

void Skeleton::finalize() {
    // fixed link as base, always number 0
    if (links_.find("world") == links_.end()) {
        links_["world"] = std::make_shared<Link>("world");
        links_["world"]->setMass(0);
        links_["world"]->setInertia(Eigen::Matrix3d::Zero());
    }

    std::string base_link = "world";
    int idx = 0;
    for (const auto &node : connect_graph_.nodes()) {
        if (!node.second->in_degree) {
            std::string root_name = node.second->identifier;
            if (root_name != base_link) {
                std::string base_joint = "world_base_joint_" + std::to_string(idx);
                joints_[base_joint] = std::make_shared<FloatingJoint>(base_joint);
                joints_[base_joint]->setChildParentLink(root_name, base_link);
                connect_graph_.addNode(base_link);
                connect_graph_.addEdge(base_link, root_name, base_joint);
                ++idx;
            }
        }
    }
    numbering();
    // debug info
    for (auto &j : joint_index) {
        VLogging.getLogger("Skeleton").VDebug("joint id={}, joint name={}", j.first, j.second);
    }
    for (auto &l : link_index) {
        VLogging.getLogger("Skeleton").VDebug("link id={}, link name={}", l.first, l.second);
    }
    for (auto &l : pred_link_of_joint) {
        VLogging.getLogger("Skeleton").VDebug("joint id={}, pred link id={}", l.first, l.second);
    }
    for (auto &l : succ_link_of_joint) {
        VLogging.getLogger("Skeleton").VDebug("joint id={}, succ link id={}", l.first, l.second);
    }
    for (auto &l : parent_link) {
        VLogging.getLogger("Skeleton").VDebug("link id={}, parent link id={}", l.first, l.second);
    }
    for (auto &l : path_joints) {
        VLogging.getLogger("Skeleton").VDebug("link id={}", l.first);
        for (auto &id : path_joints[l.first]) {
            VLogging.getLogger("Skeleton").VDebug("path joint id={}", id);
        }
    }

    for (int joint_id = 1; joint_id <= joints_.size(); ++joint_id) {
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
        for (const auto &succ : connect_graph_.succ(child_name)) {
            std::shared_ptr<Joint> &child_joint = joints_[connect_graph_.edge(child_name, succ.first)->attr];
            child_joint->setTransformParent(joint);
        }
        DOF_ += joint->degreeOfFreedom();
        config_length_ += joint->configLength();
        joint->setRestFrame(joint->frame());
    }

    for (auto it = links_.begin(); it != links_.end(); ++it) {
        std::shared_ptr<Link> &link = it->second;
        link->setRestFrame(link->frame());
        VLogging.getLogger("link").VWarning("link name={}, origin={},axis_x={},axis_y={},axis_z={}", link->name(),
                                            link->worldOrigin(), link->worldAxis(utils::AXIS_X),
                                            link->worldAxis(utils::AXIS_Y), link->worldAxis(utils::AXIS_Z));
        link->geometries().visit([](auto &&geo) {
            geo->setRestFrame(geo->frame(), true);
            VLogging.getLogger("link").VWarning(
                "geometry name={} origin={},axis_x={},axis_y={},axis_z={}", geo->getMesh()->name(), geo->worldOrigin(),
                geo->worldAxis(utils::AXIS_X), geo->worldAxis(utils::AXIS_Y), geo->worldAxis(utils::AXIS_Z));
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
    for (auto it = joints_.begin(); it != joints_.end(); ++it) {
        std::shared_ptr<Joint> &joint = it->second;
        VLogging.getLogger("joint").VWarning("joint name={}, origin={},axis_x={},axis_y={},axis_z={}", joint->name(),
                                             joint->worldOrigin(), joint->worldAxis(utils::AXIS_X),
                                             joint->worldAxis(utils::AXIS_Y), joint->worldAxis(utils::AXIS_Z));
    }
}

} // namespace kinematics
} // namespace physics
} // namespace vernon
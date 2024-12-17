#include "skeleton.h"
#include "geometry/algorithm/quick_hull.h"
#include "logger/logger.h"

namespace Vernon {
namespace PhysicsEngine {
namespace Kinematics {

Skeleton::Skeleton() : DOF(0) {}

void Skeleton::addLink(const std::shared_ptr<Link> &link) {
    // joint_link_graph.addNode(link->name());
    // new connect graph
    connect_graph.addNode(link->name());
    links[link->name()] = link;
    // system.addNode(link);
    // for (auto &geo : link->getGeometry()) {
    //     system.addNode(geo);
    // }
    // transform_tree.buildNode(&link->shape()->transform);
    if (link->colliders().empty()) {
        // generate a convex collider
        int index = 0;
        link->geometries().visit([&](auto &&geo) {
            if (auto mesh = dynamic_cast<Geometry::PolygonMesh *>(geo)) {
                // Geometry::QuickHull quick_hull(mesh);
                // std::shared_ptr<Geometry::PolygonMesh> poly(quick_hull.generate());
                // poly->name() = Utils::format("{}_collider_{}", link->name(), index);
                // poly->frame() = geo->frame();
                // link->addCollider(poly);
                ++index;
            }
        });
    }
}

void Skeleton::addJoint(const std::shared_ptr<Joint> &joint) {
    // new connect graph
    if (connect_graph.node(joint->childLinkName())->in_degree >= 1) {
        // graph has circle
        chord_joints.insert(connect_graph.edge(joint->parentLinkName(), joint->childLinkName())->attr);
    } else {
        connect_graph.addEdge(joint->parentLinkName(), joint->childLinkName(), joint->name());
    }
    joints[joint->name()] = joint;
}

void Skeleton::numbering() {
    int link_idx = 0;
    connect_graph.DFS("world", [&](Utils::GraphNode<std::string> *node) {
        links[node->identifier]->link_id = link_idx++;
        link_index[link_idx - 1] = node->identifier;
        Utils::println("node name={}, id={}", node->identifier, link_idx - 1);
        if (connect_graph.node(node->identifier)->in_degree) {
            const std::string &j_name =
                connect_graph.edge(connect_graph.pred(node->identifier).begin()->first, node->identifier)->attr;
            joints[j_name]->joint_id = links[node->identifier]->link_id;
            joint_index[links[node->identifier]->link_id] = j_name;
        }
    });
    // update chord joint (lead to close-loop)
    int j_id = links.size();
    for (auto &chord : chord_joints) {
        joints[chord]->joint_id = j_id++;
        joint_index[joints[chord]->joint_id] = chord;
    }
    // update parent-children relation
    for (auto &node : connect_graph.nodes()) {
        int link_id = links[node.second->identifier]->link_id;
        for (auto &succ_node : connect_graph.succ(node.first))
            children_links[link_id].emplace_back(links[succ_node.first]->link_id);
        for (auto &pred_node : connect_graph.pred(node.first))
            parent_link[link_id] = links[pred_node.first]->link_id;
    }
    // update joint succ/pred link info
    for (auto it = joints.begin(); it != joints.end(); ++it) {
        pred_link_of_joint[it->second->joint_id] = links[it->second->parentLinkName()]->link_id;
        succ_link_of_joint[it->second->joint_id] = links[it->second->childLinkName()]->link_id;
    }
    // update link path to root
    for (auto it = links.begin(); it != links.end(); ++it) {
        std::string cur_name = it->first;
        while (connect_graph.node(cur_name)->in_degree) {
            path_joints[it->second->link_id].emplace_back(links[cur_name]->link_id);
            cur_name = connect_graph.pred(cur_name).begin()->second->identifier;
        }
    }
}

void Skeleton::finalize() {
    // fixed link as base, always number 0
    if (links.find("world") == links.end()) {
        links["world"] = std::make_shared<Link>("world");
    }

    std::string base_link = "world";
    int idx = 0;
    for (const auto &node : connect_graph.nodes()) {
        if (!node.second->in_degree) {
            std::string root_name = node.second->identifier;
            if (root_name != base_link) {
                std::string base_joint = "world_base_joint_" + std::to_string(idx);
                joints[base_joint] = std::make_shared<FloatingJoint>(base_joint);
                joints[base_joint]->setChildParentLink(root_name, base_link);
                connect_graph.addNode(base_link);
                connect_graph.addEdge(base_link, root_name, base_joint);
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

    for (int joint_id = 1; joint_id <= joints.size(); ++joint_id) {
        Joint *joint = getJoint(joint_id).get();
        std::string parent_name = joint->parentLinkName();
        std::string child_name = joint->childLinkName();
        Utils::println("parent link={}, child link={}", parent_name, child_name);

        // add child links and geometry
        joint->addChild(links[child_name].get());
        links[child_name]->geometries().visit([joint](auto &&geo) { joint->addChild(geo); });
        links[child_name]->colliders().visit([joint](auto &&cld) { joint->addChild(cld); });

        // add child joints
        for (const auto &succ : connect_graph.succ(child_name)) {
            std::shared_ptr<Joint> &child_joint = joints[connect_graph.edge(child_name, succ.first)->attr];
            joint->addChild(child_joint.get());
        }
        DOF += joint->degreeOfFreedom();
    }
    // update frame parameters
    getJoint(1)->updateFrameFromLocal();

    for (auto it = links.begin(); it != links.end(); ++it) {
        std::shared_ptr<Link> &link = it->second;
        VLogging.getLogger("link").VWarning("link name={}, origin={},axis_x={},axis_y={},axis_z={}", link->name(),
                                            link->frame().origin(), link->frame().axis(Utils::AXIS_X),
                                            link->frame().axis(Utils::AXIS_Y), link->frame().axis(Utils::AXIS_Z));
        link->geometries().visit([](auto &&geo) {
            VLogging.getLogger("link").VWarning("geometry name={} origin={},axis_x={},axis_y={},axis_z={}", geo->name(),
                                                geo->frame().origin(), geo->frame().axis(Utils::AXIS_X),
                                                geo->frame().axis(Utils::AXIS_Y), geo->frame().axis(Utils::AXIS_Z));
            VLogging.getLogger("link").VWarning("world rotation={}, center={}", geo->frame().getWorldRotation(),
                                                geo->center());
            geo->rotateInRefFrame(geo->frame().getWorldRotation(), Utils::Frame3f(), Utils::UpdateObject);
            geo->translateInRefFrame(geo->frame().origin(), Utils::Frame3f(), Utils::UpdateObject);
        });
        link->colliders().visit([](auto &&cld) {
            VLogging.getLogger("link").VWarning("collider name={} origin={},axis_x={},axis_y={},axis_z={}", cld->name(),
                                                cld->frame().origin(), cld->frame().axis(Utils::AXIS_X),
                                                cld->frame().axis(Utils::AXIS_Y), cld->frame().axis(Utils::AXIS_Z));
            cld->rotateInRefFrame(cld->frame().getWorldRotation(), Utils::Frame3f(), Utils::UpdateObject);
            cld->translateInRefFrame(cld->frame().origin(), Utils::Frame3f(), Utils::UpdateObject);
        });
    }
    for (auto it = joints.begin(); it != joints.end(); ++it) {
        std::shared_ptr<Joint> &joint = it->second;
        VLogging.getLogger("joint").VWarning("joint name={}, origin={},axis_x={},axis_y={},axis_z={}", joint->name(),
                                             joint->frame().origin(), joint->frame().axis(Utils::AXIS_X),
                                             joint->frame().axis(Utils::AXIS_Y), joint->frame().axis(Utils::AXIS_Z));
    }
}

void Skeleton::render(Scene *scene) {}

} // namespace Kinematics
} // namespace PhysicsEngine
} // namespace Vernon
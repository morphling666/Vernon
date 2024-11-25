#include "skeleton.h"
#include "geometry/algorithm/quick_hull.h"
#include "logger/logger.h"

namespace Vernon {
namespace PhysicsEngine {
namespace Kinematics {

Skeleton::Skeleton() : DOF(0) {}

Skeleton::Skeleton(const std::string &name) : DOF(0), _name(name) {}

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
        std::cout << "node name=" << node->identifier << ",id=" << link_idx - 1 << std::endl;
        if (connect_graph.node(node->identifier)->in_degree) {
            const std::string &j_name =
                connect_graph.edge(connect_graph.pred(node->identifier).begin()->first, node->identifier)->attr;
            joints[j_name]->joint_id = links[node->identifier]->link_id;
            joint_index[links[node->identifier]->link_id] = j_name;
        }
    });
    std::cout << "3" << std::endl;
    int j_id = links.size();
    for (auto &chord : chord_joints) {
        joints[chord]->joint_id = j_id++;
        joint_index[joints[chord]->joint_id] = chord;
    }
    std::cout << "4" << std::endl;
    for (auto &node : connect_graph.nodes()) {
        int link_id = links[node.second->identifier]->link_id;
        for (auto &succ_node : connect_graph.succ(node.first))
            children_links[link_id].emplace_back(links[succ_node.first]->link_id);
        for (auto &pred_node : connect_graph.pred(node.first))
            parent_link[link_id] = links[pred_node.first]->link_id;
    }
    std::cout << "5" << std::endl;
    for (auto it = joints.begin(); it != joints.end(); ++it) {
        pred_link_of_joint[it->second->joint_id] = links[it->second->parentLinkName()]->link_id;
        succ_link_of_joint[it->second->joint_id] = links[it->second->childLinkName()]->link_id;
    }
    std::cout << "6" << std::endl;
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
    if (links.find("world") == links.end())
        links["world"] = std::make_shared<Link>("world");

    std::string base_link = "world";
    int idx = 0;
    for (auto &node : connect_graph.nodes()) {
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
    for (auto &j : joint_index) {
        std::cout << "joint id=" << j.first << ", joint name=" << j.second << std::endl;
    }
    for (auto &l : link_index) {
        std::cout << "link id=" << l.first << ", link name=" << l.second << std::endl;
    }
    for (auto &l : pred_link_of_joint) {
        std::cout << "joint id=" << l.first << ", pred link id=" << l.second << std::endl;
    }
    for (auto &l : succ_link_of_joint) {
        std::cout << "joint id=" << l.first << ", succ link id=" << l.second << std::endl;
    }
    for (auto &l : parent_link) {
        std::cout << "link id=" << l.first << ", parent link id=" << l.second << std::endl;
    }
    for (auto &l : path_joints) {
        std::cout << "link id=" << l.first;
        for (auto &id : path_joints[l.first])
            std::cout << ", path joint id=" << id << " ";
        std::cout << std::endl;
    }

    for (int joint_id = 1; joint_id <= joints.size(); ++joint_id) {
        std::shared_ptr<Joint> joint = getJoint(joint_id);
        std::string parent_name = joint->parentLinkName();
        std::string child_name = joint->childLinkName();
        Utils::println("parent link={}, child link={}", parent_name, child_name);

        // add child links and geometry
        joint->addChild(links[child_name].get());
        links[child_name]->geometries().visit([&](auto &&geo) { joint->addChild(geo); });
        links[child_name]->colliders().visit([&](auto &&cld) { joint->addChild(cld); });
        // for (auto &geo : links[child_name]->geometries()) {
        //     joint->addChild(&std::get<Geometry::PolygonMesh>(geo.second));
        // }
        // for (auto &cld : links[child_name]->colliders()) {
        //     // add child collider, disable first
        //     joint->addChild(cld.get());
        // }
        // add child joints
        for (auto &succ : connect_graph.succ(child_name)) {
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
        link->geometries().visit([&](auto &&geo) {
            if (auto mesh = dynamic_cast<Geometry::PolygonMesh *>(geo)) {
                VLogging.getLogger("link").VWarning(
                    "geometry name={} origin={},axis_x={},axis_y={},axis_z={}", mesh->name(), mesh->frame().origin(),
                    mesh->frame().axis(Utils::AXIS_X), mesh->frame().axis(Utils::AXIS_Y),
                    mesh->frame().axis(Utils::AXIS_Z));
                VLogging.getLogger("link").VWarning("world rotation={}, center={}", mesh->frame().getWorldRotation(),
                                                    mesh->center());
                mesh->rotateInRefFrame(mesh->frame().getWorldRotation(), Utils::Frame3f(), Utils::UpdateObject);
                mesh->translateInRefFrame(mesh->frame().origin(), Utils::Frame3f(), Utils::UpdateObject);
            }
        });
        link->colliders().visit([&](auto &&cld) {
            VLogging.getLogger("link").VWarning("collider name={} origin={},axis_x={},axis_y={},axis_z={}", cld->name(),
                                                cld->frame().origin(), cld->frame().axis(Utils::AXIS_X),
                                                cld->frame().axis(Utils::AXIS_Y), cld->frame().axis(Utils::AXIS_Z));
            cld->rotateInRefFrame(cld->frame().getWorldRotation(), Utils::Frame3f(), Utils::UpdateObject);
            cld->translateInRefFrame(cld->frame().origin(), Utils::Frame3f(), Utils::UpdateObject);
        });
        // for (auto &geometry : link->geometries()) {
        //     auto mesh = std::get<Geometry::PolygonMesh>(geometry.second);
        //     VLogging.getLogger("link").VWarning("geometry name={} origin={},axis_x={},axis_y={},axis_z={}",
        //     mesh.name(),
        //                                         mesh.frame().origin(), mesh.frame().axis(Utils::AXIS_X),
        //                                         mesh.frame().axis(Utils::AXIS_Y), mesh.frame().axis(Utils::AXIS_Z));
        //     VLogging.getLogger("link").VWarning("world rotation={}, center={}", mesh.frame().getWorldRotation(),
        //                                         mesh.center());
        //     mesh.rotateInRefFrame(mesh.frame().getWorldRotation(), Utils::Frame3f{}, Utils::UpdateObject);
        //     mesh.translateInRefFrame(mesh.frame().origin(), Utils::Frame3f{}, Utils::UpdateObject);
        // }
        // for (auto &cld : link->getCollider()) {
        //     VLogging.getLogger("link").VWarning("collider name={} origin={},axis_x={},axis_y={},axis_z={}",
        //                 cld->name(), cld->frame().origin(), cld->frame().axis(Utils::AXIS_X),
        //                 cld->frame().axis(Utils::AXIS_Y), cld->frame().axis(Utils::AXIS_Z));
        //     cld->rotateInRefFrame(cld->frame().getWorldRotation(), Utils::Frame3f{}, Utils::UpdateObject);
        //     cld->translateInRefFrame(cld->frame().origin(), Utils::Frame3f{}, Utils::UpdateObject);
        // }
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
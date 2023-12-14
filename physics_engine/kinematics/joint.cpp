#include "joint.h"
#include "geometry/algorithm/quick_hull.h"
#include "logger/logger.h"

namespace Vernon {
namespace PhysicsEngine {
namespace Kinematics {

#define PARALLEL 0
#define INTERSECT 1
#define NON_PLANNAR 2

class StraightLine {
public:
    StraightLine(const Eigen::Vector3f &pos, const Eigen::Vector3f &dir) : position(pos), direction(dir.normalized()) {}
    Eigen::Vector3f position;
    Eigen::Vector3f direction;
};

void Joint::setChildParentLink(const std::string &child_name, const std::string &parent_name) {
    child_link_name = child_name;
    parent_link_name = parent_name;
}

Link::Link(const std::string &name) : Primitive(name), _mass(0) { _inertia.setZero(); }

void Link::addGeometry(const std::shared_ptr<Geometry::PolygonMesh> &mesh) { geometry.emplace_back(mesh); }

void Link::addCollider(const std::shared_ptr<Geometry::PolygonMesh> &cld) { collider.emplace_back(cld); }

void Link::render(Scene *scene) {
    for (auto &geo : geometry) {
        geo->renderFace(scene);
    }
}

Skeleton::Skeleton() : DOF(0) {}

Skeleton::Skeleton(const std::string &name) : DOF(0), _name(name) {}

void Skeleton::addLink(const std::shared_ptr<Link> &link) {
    joint_link_graph.addNode(link->name());
    // new connect graph
    connect_graph.addNode(link->name());
    links[link->name()] = link;
    link->setTransformTreeSystem(&system);
    system.addNode(link);
    for (auto &geo : link->getGeometry()) {
        system.addNode(geo);
    }
    if (!link->getCollider().size()) {
        // generate a convex collider
        for (auto &geo : link->getGeometry()) {
            std::cout << "geo name=" << geo->name() << std::endl;
            try {
                Geometry::QuickHull quick_hull(geo.get());
                std::shared_ptr<Geometry::PolygonMesh> poly;
                poly.reset(quick_hull.generate());
                link->addCollider(poly);
            } catch (const std::runtime_error &e) {
            }
        }
    }
}

void Skeleton::addJoint(const std::shared_ptr<Joint> &joint) {
    joint_link_graph.addNode(joint->name());
    joint_link_graph.addEdge(joint->name(), joint->childLinkName());
    joint_link_graph.addEdge(joint->parentLinkName(), joint->name());
    // new connect graph
    if (connect_graph.node(joint->childLinkName())->in_degree >= 1) {
        // graph has circle
        chord_joints.insert(connect_graph.edge(joint->parentLinkName(), joint->childLinkName())->attr);
    } else {
        connect_graph.addEdge(joint->parentLinkName(), joint->childLinkName(), joint->name());
    }
    joints[joint->name()] = joint;
    joint->setTransformTreeSystem(&system);
    system.addNode(joint);
}

void Skeleton::finalize() {
    // fixed link as base, always number 0
    if (links.find("world") == links.end())
        links["world"] = std::make_shared<Link>("world");
    connect_graph.printGraph();
    for (auto it = joints.begin(); it != joints.end(); ++it) {
        std::string parent_name = it->second->parentLinkName();
        std::string child_name = it->second->childLinkName();
        std::cout << "parent=" << it->second->name() << ",child=" << child_name << std::endl;
        system.setParentChild(it->second, links[child_name]);
        for (auto &geo : links[child_name]->getGeometry()) {
            std::cout << "parent=" << it->second->name() << ",child=" << geo->name() << std::endl;
            system.setParentChild(it->second, geo);
        }
        for (auto &cld : links[child_name]->getCollider()) {
            std::cout << "parent=" << it->second->name() << ",child=" << cld->name() << std::endl;
            system.setParentChild(it->second, cld);
        }
        if (joint_link_graph.pred(parent_name).size()) {
            auto parent_it = joint_link_graph.pred(parent_name).begin();
            std::cout << "parent=" << parent_it->first << ",child=" << it->second->name() << std::endl;
            system.setParentChild(joints[parent_it->first], it->second);
        }
        DOF += it->second->degreeOfFreedom();
    }
    std::cout << "1" << std::endl;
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
                system.setParentChild(joints[base_joint], links[root_name]);
                for (auto &geo : links[root_name]->getGeometry()) {
                    system.setParentChild(joints[base_joint], geo);
                }
                for (auto &cld : links[root_name]->getCollider()) {
                    system.setParentChild(joints[base_joint], cld);
                }
                for (auto &suc : joint_link_graph.succ(root_name)) {
                    system.setParentChild(joints[base_joint], joints[suc.first]);
                }
                DOF += 6;
                ++idx;
            }
        }
    }
    std::cout << "2" << std::endl;
    int link_idx = 0;
    connect_graph.DFS(base_link, [&](Utils::GraphNode<std::string> *node) {
        links[node->identifier]->link_id = link_idx++;
        link_index[link_idx - 1] = node->identifier;
        std::cout << "node name=" << node->identifier << ",id=" << link_idx - 1 << std::endl;
        if (connect_graph.node(node->identifier)->in_degree) {
            std::string &j_name =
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
    std::cout << "7" << std::endl;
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
    system.updateTransformTreeFromLocal();
    system.printHierarchy();
    for (auto it = links.begin(); it != links.end(); ++it) {
        VernonLogging.getLogger("link").VWarning("link name={}, origin={},axis_x={},axis_y={},axis_z={}", it->first,
                                                 it->second->transform.origin, it->second->transform.axis_x,
                                                 it->second->transform.axis_y, it->second->transform.axis_z);
        for (auto &geo : it->second->getGeometry()) {
            VernonLogging.getLogger("link").VWarning("geometry name={} origin={},axis_x={},axis_y={},axis_z={}",
                                                     geo->name(), geo->transform.origin, geo->transform.axis_x,
                                                     geo->transform.axis_y, geo->transform.axis_z);
            geo->rotate(geo->transform.getWorldRotation());
            geo->translate(geo->transform.origin);
        }
        for (auto &cld : it->second->getCollider()) {
            VernonLogging.getLogger("link").VWarning("collider name={} origin={},axis_x={},axis_y={},axis_z={}",
                                                     cld->name(), cld->transform.origin, cld->transform.axis_x,
                                                     cld->transform.axis_y, cld->transform.axis_z);
            cld->rotate(cld->transform.getWorldRotation());
            cld->translate(cld->transform.origin);
        }
    }
    for (auto it = joints.begin(); it != joints.end(); ++it) {
        VernonLogging.getLogger("joint").VWarning("joint name={}, origin={},axis_x={},axis_y={},axis_z={}", it->first,
                                                  it->second->transform.origin, it->second->transform.axis_x,
                                                  it->second->transform.axis_y, it->second->transform.axis_z);
    }
}

void Skeleton::render(Scene *scene) {
    for (auto it = links.begin(); it != links.end(); ++it) {
        it->second->render(scene);
    }
}

} // namespace Kinematics
} // namespace PhysicsEngine
} // namespace Vernon

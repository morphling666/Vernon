#include "joint.h"

namespace Vernon {
namespace Kinematic {

#define PARALLEL 0
#define INTERSECT 1
#define NON_PLANNAR 2

class StraightLine {
public:
    StraightLine(const VernonVector3 &pos, const VernonVector3 &dir) : position(pos), direction(dir.normalized()) {}
    VernonVector3 position;
    VernonVector3 direction;
};

int commonPerpendicular(const StraightLine &line1, const StraightLine &line2, VernonVector3 &start,
                        VernonVector3 &end) {
    return 0;
}

void VernonJoint::setChildParentLink(const std::string &child_name, const std::string &parent_name) {
    child_link_name = child_name;
    parent_link_name = parent_name;
}

VernonLink::VernonLink(const std::string &name) : _name(name) {}

void VernonLink::render() {
    for (auto &geo : geometry) {
        geo->renderFace();
    }
}

Skeleton::Skeleton() {}

void Skeleton::buildSkeleton() {}

void Skeleton::addLink(const std::shared_ptr<VernonLink> &link) {
    joint_link_graph.addNode(link->name());
    links[link->name()] = link;
}

void Skeleton::addJoint(const std::shared_ptr<VernonJoint> &joint) {
    joint_link_graph.addNode(joint->name());
    joint_link_graph.addEdge(joint->childLinkName(), joint->name());
    joint_link_graph.addEdge(joint->name(), joint->parentLinkName());
    joints[joint->name()] = joint;
}

void Skeleton::updateTransform(const std::string &node_name, bool is_link) {
    bool is_succ_link = !is_link;
    for (auto node : joint_link_graph.succ(node_name)) {
        if (is_succ_link) {
            links[node->identifier]->transform.updateCoordinate();
        } else {
            joints[node->identifier]->transform.updateCoordinate();
        }
        updateTransform(node->identifier, is_succ_link);
    }
}

void Skeleton::finalize() {
    for (auto it = joints.begin(); it != joints.end(); ++it) {
        std::string link_name = joint_link_graph.pred(it->first)[0]->identifier;
        std::string joint_name = joint_link_graph.pred(link_name)[0]->identifier;
        links[link_name]->transform.setParent(&joints[joint_name]->transform);
        for (auto &geo : links[link_name]->getGeometry()) {
            geo->transform.setParent(&joints[joint_name]->transform);
        }
        it->second->transform.setParent(&joints[joint_name]->transform);
    }
    std::string base_link_name;
    for (auto it = joint_link_graph.nodes().begin(); it != joint_link_graph.nodes().end(); ++it) {
        if (it->second->in_degree == 0) {
            base_link_name = it->first;
            break;
        }
    }
    if (links.find(base_link_name) != links.end()) {
        links[base_link_name]->transform.origin = links[base_link_name]->transform.local_origin;
        links[base_link_name]->transform.axis_x = links[base_link_name]->transform.local_axis_x;
        links[base_link_name]->transform.axis_y = links[base_link_name]->transform.local_axis_y;
        links[base_link_name]->transform.axis_z = links[base_link_name]->transform.local_axis_z;
    }
    for (auto node : joint_link_graph.succ(base_link_name)) {
        joints[node->identifier]->transform.origin = joints[node->identifier]->transform.local_origin;
        joints[node->identifier]->transform.axis_x = joints[node->identifier]->transform.local_axis_x;
        joints[node->identifier]->transform.axis_y = joints[node->identifier]->transform.local_axis_y;
        joints[node->identifier]->transform.axis_z = joints[node->identifier]->transform.local_axis_z;
        updateTransform(node->identifier, false);
    }
    for (auto it = links.begin(); it != links.end(); ++it) {
        for (auto &geo : it->second->getGeometry()) {
            geo->transform.updateCoordinate();
            Eigen::Vector3f offset = geo->transform.origin;
        }
    }
}

void Skeleton::render() {
    for (auto it = links.begin(); it != links.end(); ++it) {
        it->second->render();
    }
}

} // namespace Kinematic
} // namespace Vernon

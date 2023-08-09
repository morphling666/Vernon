#include "joint.h"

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

int commonPerpendicular(const StraightLine &line1, const StraightLine &line2, Eigen::Vector3f &start,
                        Eigen::Vector3f &end) {
    return 0;
}

void VernonJoint::setChildParentLink(const std::string &child_name, const std::string &parent_name) {
    child_link_name = child_name;
    parent_link_name = parent_name;
}

VernonLink::VernonLink(const std::string &name) : Primitive(name) {}

void VernonLink::render(Scene *scene) {
    for (auto &geo : geometry) {
        geo->renderFace(scene);
    }
}

Skeleton::Skeleton() {}

void Skeleton::buildSkeleton() {}

void Skeleton::addLink(const std::shared_ptr<VernonLink> &link) {
    joint_link_graph.addNode(link->name());
    links[link->name()] = link;
    link->setTransformTreeSystem(&system);
    system.addNode(link);
    for (auto &geo : link->getGeometry()) {
        system.addNode(geo);
        system.setParentChild(link, geo);
    }
}

void Skeleton::addJoint(const std::shared_ptr<VernonJoint> &joint) {
    joint_link_graph.addNode(joint->name());
    joint_link_graph.addEdge(joint->childLinkName(), joint->name());
    joint_link_graph.addEdge(joint->name(), joint->parentLinkName());
    joints[joint->name()] = joint;
    joint->setTransformTreeSystem(&system);
    system.addNode(joint);
}

void Skeleton::finalize() {
    for (auto it = joints.begin(); it != joints.end(); ++it) {
        std::string name = it->second->parentLinkName();
        system.setParentChild(it->second, links[it->second->childLinkName()]);
        if (joint_link_graph.pred(name).size()) {
            system.setParentChild(joints[joint_link_graph.pred(name)[0]->identifier], it->second);
        }
    }
    system.updateTransformTreeFromLocal();
    for (auto it = links.begin(); it != links.end(); ++it) {
        for (auto &geo : it->second->getGeometry()) {
            geo->rotate(geo->transform.getWorldRotation());
            geo->translate(geo->transform.origin);
        }
    }
}

void Skeleton::render(Scene *scene) {
    for (auto it = links.begin(); it != links.end(); ++it) {
        it->second->render(scene);
    }
}

} // namespace Kinematic
}
} // namespace Vernon

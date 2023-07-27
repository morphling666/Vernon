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
    skeleton.addNode(link->name());
    links[link->name()] = link;
}

void Skeleton::addJoint(const std::shared_ptr<VernonJoint> &joint) {
    skeleton.addNode(joint->name());
    skeleton.addEdge(joint->childLinkName(), joint->name());
    skeleton.addEdge(joint->name(), joint->parentLinkName());
    joints[joint->name()] = joint;
}

void Skeleton::render() {
    for (auto it = links.begin(); it != links.end(); ++it) {
        it->second->render();
    }
}

} // namespace Kinematic
} // namespace Vernon

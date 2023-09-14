#include "joint.h"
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

int commonPerpendicular(const StraightLine &line1, const StraightLine &line2, Eigen::Vector3f &start,
                        Eigen::Vector3f &end) {
    return 0;
}

void VernonJoint::setChildParentLink(const std::string &child_name, const std::string &parent_name) {
    child_link_name = child_name;
    parent_link_name = parent_name;
}

VernonLink::VernonLink(const std::string &name) : Primitive(name) {}

void VernonLink::addGeometry(const std::shared_ptr<Geometry::PolygonMesh> &mesh) { geometry.emplace_back(mesh); }

void VernonLink::render(Scene *scene) {
    for (auto &geo : geometry) {
        geo->renderFace(scene);
    }
}

Skeleton::Skeleton() : DOF(0) {}

void Skeleton::buildSkeleton() {}

void Skeleton::addLink(const std::shared_ptr<VernonLink> &link) {
    joint_link_graph.addNode(link->name());
    links[link->name()] = link;
    link->setTransformTreeSystem(&system);
    system.addNode(link);
    for (auto &geo : link->getGeometry()) {
        system.addNode(geo);
    }
}

void Skeleton::addJoint(const std::shared_ptr<VernonJoint> &joint) {
    joint_link_graph.addNode(joint->name());
    joint_link_graph.addEdge(joint->name(), joint->childLinkName());
    joint_link_graph.addEdge(joint->parentLinkName(), joint->name());
    joints[joint->name()] = joint;
    joint->setTransformTreeSystem(&system);
    system.addNode(joint);
}

void Skeleton::finalize() {
    for (auto it = joints.begin(); it != joints.end(); ++it) {
        std::string parent_name = it->second->parentLinkName();
        std::string child_name = it->second->childLinkName();
        std::cout << "parent=" << it->second->name() << ",child=" << child_name << std::endl;
        system.setParentChild(it->second, links[child_name]);
        for (auto &geo : links[child_name]->getGeometry()) {
            std::cout << "parent=" << it->second->name() << ",child=" << geo->name() << std::endl;
            system.setParentChild(it->second, geo);
        }
        if (joint_link_graph.pred(parent_name).size()) {
            auto parent_it = joint_link_graph.pred(parent_name).begin();
            std::cout << "parent=" << parent_it->first << ",child=" << it->second->name() << std::endl;
            system.setParentChild(joints[parent_it->first], it->second);
        }
        DOF += it->second->degreeOfFreedom();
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

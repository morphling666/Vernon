#include "logger/logger.h"
// #include "physics_engine/kinematics/joint.h"
#include "robot.h"

namespace vernon {
namespace robotics {

Robot::Robot(std::string name) : ObjectGroup(std::move(name)) {}

void Robot::addLink(const std::shared_ptr<physics::kinematics::Link> &link) { _skeleton.addLink(link); }

void Robot::addJoint(const std::shared_ptr<physics::kinematics::Joint> &joint) { _skeleton.addJoint(joint); }

void Robot::build() {
    _skeleton.finalize();
    // after finalize, maybe some extra links (world link)/joints (floating-base joint) will be added
    for (auto &link : _skeleton.getLinks()) {
        packIntoGroup(link.second, false);
    }

    for (auto &joint : _skeleton.getJoints()) {
        packIntoGroup(joint.second, false);
    }
    // set robot as world link's parent
    _skeleton.getLink(0)->setTransformParent(this);
    // set robot as base joint's(fixed/floating joint) parent
    _skeleton.getJoint(1)->setTransformParent(this);

    utils::println("robot={}, DoF={}", name(), degreeOfFreedom());
    physics_material = std::make_unique<physics::MultiBody>(&_skeleton);

    Eigen::VectorXd gv(_skeleton.degreeOfFreedom());
    gv.setZero();
    Eigen::VectorXd configuration(_skeleton.configLength());
    configuration.setZero();
    setStateVector(configuration, gv);
}

int Robot::configLength() const { return _skeleton.configLength(); }

void Robot::setStateVector(const Eigen::VectorXd &configuration, const Eigen::VectorXd &gv) {
    int dof = _skeleton.degreeOfFreedom();
    if (auto multibody = dynamic_cast<physics::MultiBody *>(physicsMaterial())) {
        multibody->updateConfiguration(gv, configuration);
    }
}

} // namespace robotics
} // namespace vernon

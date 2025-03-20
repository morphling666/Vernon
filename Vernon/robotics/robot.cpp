#include "logger/logger.h"
// #include "physics_engine/kinematics/joint.h"
#include "robot.h"

namespace vernon {
namespace robotics {

Robot::Robot(std::string name) : ObjectGroup(std::move(name)) {}

void Robot::addLink(const std::shared_ptr<physics::kinematics::Link> &link) { skeleton_.addLink(link); }

void Robot::addJoint(const std::shared_ptr<physics::kinematics::Joint> &joint) { skeleton_.addJoint(joint); }

void Robot::addActuator(const std::shared_ptr<physics::kinematics::Actuator> &actuator) {
    skeleton_.addActuator(actuator);
}

void Robot::build() {
    skeleton_.finalize();
    // after finalize, maybe some extra links (world link)/joints (floating-base joint) will be added
    for (auto &link : skeleton_.links()) {
        packIntoGroup(link.second, false);
    }

    for (auto &joint : skeleton_.joints()) {
        packIntoGroup(joint.second, false);
    }
    // set robot as world link's parent
    skeleton_.getLinkById(0)->setTransformParent(this);
    // set robot as base joint's(fixed/floating joint) parent
    skeleton_.getJointById(1)->setTransformParent(this);

    utils::println("robot={}, DoF={}", name(), degreeOfFreedom());
    physics_material = std::make_unique<physics::MultiBody>(&skeleton_);

    Eigen::VectorXd gv(skeleton_.degreeOfFreedom());
    gv.setZero();
    Eigen::VectorXd configuration(skeleton_.configLength());
    configuration.setZero();
    setStateVector(configuration, gv);
}

int Robot::configLength() const { return skeleton_.configLength(); }

void Robot::setStateVector(const Eigen::VectorXd &configuration, const Eigen::VectorXd &gv) {
    int dof = skeleton_.degreeOfFreedom();
    if (auto multibody = dynamic_cast<physics::MultiBody *>(physicsMaterial())) {
        multibody->updateConfiguration(gv, configuration);
    }
}

} // namespace robotics
} // namespace vernon

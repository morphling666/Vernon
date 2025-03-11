#include "controller/controller.h"
#include "logger/logger.h"
// #include "physics_engine/kinematics/joint.h"
#include "robot.h"

namespace Vernon {
namespace Robotics {

Robot::Robot(std::string name) : ObjectGroup(std::move(name)) {}

void Robot::addLink(const std::shared_ptr<PhysicsEngine::Kinematics::Link> &link) { _skeleton.addLink(link); }

void Robot::addJoint(const std::shared_ptr<PhysicsEngine::Kinematics::Joint> &joint) { _skeleton.addJoint(joint); }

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

    Utils::println("robot={}, DoF={}", name(), degreeOfFreedom());
    physics_material = std::make_unique<PhysicsEngine::MultiBody>(&_skeleton);

    Eigen::VectorXd gv(_skeleton.degreeOfFreedom());
    gv.setZero();
    Eigen::VectorXd configuration(_skeleton.configLength());
    configuration.setZero();
    setStateVector(configuration, gv);
}

int Robot::configLength() const { return _skeleton.configLength(); }

PhysicsEngine::MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>> *Robot::build_skeleton() {
    return new PhysicsEngine::MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>>(&_skeleton);
}

void Robot::setStateVector(const Eigen::VectorXd &configuration, const Eigen::VectorXd &gv) {
    int dof = _skeleton.degreeOfFreedom();
    if (auto multibody = dynamic_cast<PhysicsEngine::MultiBody *>(physicsMaterial())) {
        multibody->updateConfiguration(gv, configuration);
    }
}

} // namespace Robotics
} // namespace Vernon

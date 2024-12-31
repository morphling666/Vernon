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
        packIntoGroup(link.second);
    }

    for (auto &joint : _skeleton.getJoints()) {
        packIntoGroup(joint.second);
    }
    Utils::println("robot={}, DoF={}", name(), degreeOfFreedom());
    physics_material = std::make_unique<PhysicsEngine::MultiBody>(&_skeleton);

    state_vector.resize(_skeleton.degreeOfFreedom());
    state_vector.setZero();
    Eigen::VectorXd x(2 * _skeleton.degreeOfFreedom());
    x.setZero();
    setStateVector(x);
}

void Robot::setStateVector(const Eigen::VectorXd &x) {
    int dof = _skeleton.degreeOfFreedom();
    if (auto multibody = dynamic_cast<PhysicsEngine::MultiBody *>(physicsMaterial())) {
        multibody->generalizedPosition() = x.segment(0, dof);
        multibody->generalizedVelocity() = x.segment(dof, dof);
        multibody->updateConfiguration(multibody->generalizedPosition());
    }
}

} // namespace Robotics
} // namespace Vernon

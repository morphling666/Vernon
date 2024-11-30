#include "controller/controller.h"
// #include "logger/logger.h"
// #include "physics_engine/kinematics/joint.h"
#include "robot.h"
#include "scene/scene.h"
#include "urdf_loader.h"

namespace Vernon {
namespace Robotics {

Robot::Robot(const std::string &filename) {
    URDFLoader loader(filename);
    loader >> *this;
    multibody = std::make_unique<PhysicsEngine::MultiBody>(&_skeleton);
    state_vector.resize(_skeleton.degreeOfFreedom());
    state_vector.setZero();
    Eigen::VectorXd x(2 * _skeleton.degreeOfFreedom());
    x.setZero();
    // x(2) = -PI / 12;
    // x(3) = PI / 6;
    // x(1) = PI / 3;
    // x(0) = PI / 6;
    setStateVector(x);
}

void Robot::addToScene(Scene *scene) {
    for (auto &link : _skeleton.getLinks()) {
        scene->addObject(link.second);
    }
    for (auto &joint : _skeleton.getJoints()) {
        scene->addObject(joint.second);
    }
}

void Robot::attachController(const std::shared_ptr<Controller> &controller) { _controller = controller; }

void Robot::setStateVector(const Eigen::VectorXd &x) {
    int dof = _skeleton.degreeOfFreedom();
    multibody->generalizedPosition() = x.segment(0, dof);
    multibody->generalizedVelocity() = x.segment(dof, dof);
    // multibody->updateConfiguration(x.segment(0, dof));
    multibody->initializeState();
}

void Robot::setJointForce(const Eigen::VectorXd &tau) { multibody->generalizedForce() = tau; }

// new implement

RobotNew::RobotNew(std::string name) : ObjectGroup(std::move(name)) {}

void RobotNew::addLink(const std::shared_ptr<Kinematics::Link> &link) {
    packIntoGroup(link);
    _skeleton.addLink(link);
}

void RobotNew::addJoint(const std::shared_ptr<Kinematics::Joint> &joint) {
    packIntoGroup(joint);
    _skeleton.addJoint(joint);
}

void RobotNew::build() {
    _skeleton.finalize();
    state_vector.resize(_skeleton.degreeOfFreedom());
    state_vector.setZero();
    Eigen::VectorXd x(2 * _skeleton.degreeOfFreedom());
    x.setZero();
    setStateVector(x);
}

void RobotNew::setStateVector(const Eigen::VectorXd &x) {
    int dof = _skeleton.degreeOfFreedom();
    // multibody->generalizedPosition() = x.segment(0, dof);
    // multibody->generalizedVelocity() = x.segment(dof, dof);
    // multibody->initializeState();
}

} // namespace Robotics
} // namespace Vernon

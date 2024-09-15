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

// using RobotArche = ECS::ArcheType<Configuration, PhysicsEngine::Kinematics::Skeleton, PhysicsEngine::MultiBody>;

// ECS::Entity RobotSystem::addRobot(const std::string &filename) {
//     Robotics::URDFLoader loader(filename);
//     ECS::Entity robot = _manager->createEntity<RobotArche>();
//     PhysicsEngine::Kinematics::Skeleton &skeleton =
//     _manager->getComponent<PhysicsEngine::Kinematics::Skeleton>(robot); loader >> skeleton; int dof =
//     skeleton.degreeOfFreedom(); PhysicsEngine::MultiBody &multibody =
//     _manager->getComponent<PhysicsEngine::MultiBody>(robot); multibody.setSkeleton(&skeleton);
//     _manager->getComponent<Robotics::Configuration>(robot).state_vector.resize(dof);
//     _manager->getComponent<Robotics::Configuration>(robot).state_vector.setZero();
//     Eigen::VectorXf x(2 * dof);
//     x.setZero();
//     // x(1) = PI / 3;
//     x(2) = -PI / 24;
//     x(3) = PI / 12;
//     setStateVector(robot, x);
//     return robot;
// }

// void RobotSystem::setStateVector(ECS::Entity robot, const Eigen::VectorXf &x) {
//     PhysicsEngine::MultiBody &multibody = _manager->getComponent<PhysicsEngine::MultiBody>(robot);
//     int dof = multibody.skeleton()->degreeOfFreedom();
//     multibody.jointPosition() = x.block(0, 0, dof, 1);
//     multibody.jointVelocity() = x.block(dof, 0, dof, 1);
//     multibody.updateConfiguration(x.block(0, 0, dof, 1));
//     multibody.initializeState();
// }

// void RobotSystem::setJointForce(ECS::Entity robot, const Eigen::VectorXf &tau) {
//     PhysicsEngine::MultiBody &multibody = _manager->getComponent<PhysicsEngine::MultiBody>(robot);
//     int dof = multibody.skeleton()->degreeOfFreedom();
//     multibody.jointForce() = tau;
// }

} // namespace Robotics
} // namespace Vernon

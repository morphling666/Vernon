#include "controller/controller.h"
#include "physics_engine/kinematics/joint.h"
#include "scene.h"
#include "urdf_loader.h"

namespace Vernon {
namespace Robotics {

Robot::Robot(const std::string &filename) {
    URDFLoader loader(filename);
    loader >> *this;
    multibody = std::make_unique<PhysicsEngine::MultiBody>(&_skeleton);
    state_vector.resize(_skeleton.degreeOfFreedom());
    state_vector.setZero();
    Eigen::VectorXf x(2 * _skeleton.degreeOfFreedom());
    x.setZero();
    // x(2) = -PI / 12;
    // x(3) = PI / 6;
    // x(1) = PI / 3;
    setStateVector(x);
}

void Robot::attachController(const std::shared_ptr<Controller> &controller) { _controller = controller; }

void Robot::setStateVector(const Eigen::VectorXf &x) {
    int dof = _skeleton.degreeOfFreedom();
    multibody->jointPosition() = x.block(0, 0, dof, 1);
    multibody->jointVelocity() = x.block(dof, 0, dof, 1);
    multibody->updateConfiguration(x.block(0, 0, dof, 1));
}

void Robot::setJointForce(const Eigen::VectorXf &tau) {
    int dof = _skeleton.degreeOfFreedom();
    multibody->jointForce() = tau;
}

void Robot::render(Scene *scene) { _skeleton.render(scene); }

void Robot::step(float delta_t) {
    // setJointForce(_controller->calcJointForce());
}

} // namespace Robotics
} // namespace Vernon

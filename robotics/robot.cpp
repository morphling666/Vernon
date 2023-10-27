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
    // for (auto it = _skeleton.getJoints().begin(); it != _skeleton.getJoints().end(); ++it) {
    //     if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::ContinousJoint>(it->second)) {
    //         std::cout << "cotinuous" << std::endl;
    //         _skeleton.getTransformSystem().rotateWithRefCoord(joint->_name, PI / 16, Eigen::Vector3f(0, -1, 0),
    //                                                           joint->transform, Utils::UpdateOrigin);
    //     } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::RevolauteJoint>(it->second)) {
    //         std::cout << "revolute" << std::endl;
    //         _skeleton.getTransformSystem().rotateWithRefCoord(joint->_name, PI / 16, Eigen::Vector3f(0, -1, 0),
    //                                                           joint->transform, Utils::UpdateOrigin);
    //     } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::PrismaticJoint>(it->second)) {
    //         std::cout << "prismatic" << std::endl;
    //         _skeleton.getTransformSystem().translateWithRefCoord(joint->_name, Eigen::Vector3f(2, 0, 0),
    //                                                              joint->transform, Utils::UpdateOrigin);
    //     } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::PlanarJoint>(it->second)) {
    //         std::cout << "planar" << std::endl;
    //     } else {
    //         std::cout << "unknow" << std::endl;
    //     }
    // }
    Eigen::VectorXf x(2 * _skeleton.degreeOfFreedom());
    x.setZero();
    // x(2) = -PI / 12;
    // x(3) = PI / 6;
    x(1) = PI / 3;
    setStateVector(x);
}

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

void step(float delta_t) {}

} // namespace Robotics
} // namespace Vernon

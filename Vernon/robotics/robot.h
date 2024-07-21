#pragma once
#ifndef ROBOT_H
#define ROBOT_H

// #include "arch/ecs/system.h"
#include "physics_engine/multibody.h"
namespace Vernon {

class Scene;

namespace Robotics {

struct Configuration {
    // [q, q_dot]
    Eigen::VectorXd state_vector;
    // [tau] general force
    Eigen::VectorXd input_vector;
};
class Controller;
class Robot {
public:
    Robot(const std::string &filename);
    const std::string &name() const { return _skeleton.name(); }
    int degreeOfFreedom() const { return _skeleton.degreeOfFreedom(); }
    void addToScene(Scene *scene);
    void setStateVector(const Eigen::VectorXf &x);
    void setJointForce(const Eigen::VectorXf &tau);
    void attachController(const std::shared_ptr<Controller> &controller);
    // [q, q_dot]
    Eigen::VectorXd &stateVector() { return state_vector; }
    // [tau]
    Eigen::VectorXd &inputVector() { return input_vector; }
    PhysicsEngine::Kinematics::Skeleton &skeleton() { return _skeleton; }
    PhysicsEngine::MultiBody *getMulltibody() { return multibody.get(); }
    void render(Scene *scene);
    void step(float delta_t);

protected:
    Eigen::VectorXd state_vector;
    Eigen::VectorXd input_vector;
    PhysicsEngine::Kinematics::Skeleton _skeleton;
    std::unique_ptr<PhysicsEngine::MultiBody> multibody;
    std::shared_ptr<Controller> _controller;
};

// class RobotSystem : public ECS::System {
// public:
//     RobotSystem(ECS::EntityManager *manager = nullptr) : ECS::System(manager) {}
//     ECS::Entity addRobot(const std::string &filename);
//     void setStateVector(ECS::Entity robot, const Eigen::VectorXf &x);
//     void setJointForce(ECS::Entity robot, const Eigen::VectorXf &tau);
// };

} // namespace Robotics
} // namespace Vernon
#endif

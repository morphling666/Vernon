#pragma once
#ifndef ROBOT_H
#define ROBOT_H

// #include "arch/ecs/system.h"
#include "physics_engine/multibody.h"
using namespace Vernon::PhysicsEngine;

namespace Vernon {

class Scene;

namespace Robotics {

class Controller;
class Robot {
public:
    Robot(const std::string &filename);
    const std::string &name() const { return _skeleton.name(); }
    int degreeOfFreedom() const { return _skeleton.degreeOfFreedom(); }
    void addToScene(Scene *scene);
    void setStateVector(const Eigen::VectorXd &x);
    void setJointForce(const Eigen::VectorXd &tau);
    void attachController(const std::shared_ptr<Controller> &controller);
    // [q, q_dot]
    Eigen::VectorXd &stateVector() { return state_vector; }
    // [tau]
    Eigen::VectorXd &inputVector() { return input_vector; }
    PhysicsEngine::Kinematics::Skeleton &skeleton() { return _skeleton; }
    PhysicsEngine::MultiBody *getMulltibody() { return multibody.get(); }

protected:
    Eigen::VectorXd state_vector;
    Eigen::VectorXd input_vector;
    PhysicsEngine::Kinematics::Skeleton _skeleton;
    std::unique_ptr<PhysicsEngine::MultiBody> multibody;
    std::shared_ptr<Controller> _controller;
};

/// \brief robot
class RobotNew : public ObjectGroup {
public:
    RobotNew(std::string name);

    int degreeOfFreedom() const { return _skeleton.degreeOfFreedom(); }

    void addLink(const std::shared_ptr<Kinematics::Link> &link);
    void addJoint(const std::shared_ptr<Kinematics::Joint> &joint);
    void build();

    void setStateVector(const Eigen::VectorXd &x);

private:
    Eigen::VectorXd state_vector;
    Kinematics::Skeleton _skeleton;
};

} // namespace Robotics
} // namespace Vernon
#endif

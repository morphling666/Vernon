#pragma once
#ifndef ROBOT_H
#define ROBOT_H

// #include "physics_engine/kinematics/joint.h"

#include "physics_engine/multibody.h"

namespace Vernon {

class Scene;

namespace Robotics {

class Robot {
public:
    Robot(const std::string &filename);
    Eigen::VectorXd &stateVector() { return state_vector; }
    Eigen::VectorXd &inputVector() { return input_vector; }
    PhysicsEngine::Kinematics::Skeleton &skeleton() { return _skeleton; }
    void render(Scene *scene);
    void step(float delta_t);

protected:
    Eigen::VectorXd state_vector;
    Eigen::VectorXd input_vector;
    PhysicsEngine::Kinematics::Skeleton _skeleton;
    std::unique_ptr<PhysicsEngine::MultiBody> multibody;
};

} // namespace Robotics
} // namespace Vernon
#endif

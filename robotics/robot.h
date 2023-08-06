#pragma once
#ifndef ROBOT_H
#define ROBOT_H

#include "physics_engine/kinematics/joint.h"

namespace Vernon {

class Scene;

namespace Robotics {

class Robot {
public:
    Robot(const std::string &filename);
    void addToScene(Scene *scene_);
    Eigen::VectorXd &stateVector() { return state_vector; }
    Eigen::VectorXd &inputVector() { return input_vector; }
    PhysicsEngine::Kinematics::Skeleton &skeleton() { return _skeleton; }
    void render();
    void step(float delta_t);

protected:
    Scene *scene;
    Eigen::VectorXd state_vector;
    Eigen::VectorXd input_vector;
    PhysicsEngine::Kinematics::Skeleton _skeleton;
};

} // namespace Robotics
} // namespace Vernon
#endif

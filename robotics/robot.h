#pragma once
#ifndef ROBOT_H
#define ROBOT_H

#include "physical_engine/kinematic/joint.h"
#include "urdf_loader.h"

#include <string>

namespace Vernon {
class Scene;
namespace Robotics {

class Robot {
public:
    Robot(const std::string &filename);
    void addToScene(Scene *scene_);
    Eigen::VectorXd &stateVector() { return state_vector; }
    Eigen::VectorXd &inputVector() { return input_vector; }
    Vernon::Kinematic::Skeleton &skeleton() { return _skeleton; }
    void render();
    void step(float delta_t);

protected:
    Scene *scene;
    Eigen::VectorXd state_vector;
    Eigen::VectorXd input_vector;
    Vernon::Kinematic::Skeleton _skeleton;
};

} // namespace Robotics
} // namespace Vernon
#endif

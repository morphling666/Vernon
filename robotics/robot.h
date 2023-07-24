#pragma once
#ifndef ROBOT_H
#define ROBOT_H

#include "urdf_loader.h"
#include <string>

namespace Vernon {
namespace Robotics {

class Robot {
public:
    Robot(const std::string &filename);

protected:
    Eigen::VectorXd state_vector;
    Eigen::VectorXd input_vector;
    Vernon::Kinematic::Skeleton skeleton;
    //    std::unordered_map<std::string, Vernon::Kinematic::Joint> joints;
    //    std::unordered_map<std::string, Vernon::Kinematic::Link> links;
    //    std::unordered_map<std::string, Vernon::Kinematic::Actuator> actuators;
};

} // namespace Robotics
} // namespace Vernon
#endif

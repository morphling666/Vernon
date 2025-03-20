#pragma once
#ifndef ROBOT_H
#define ROBOT_H

// #include "arch/ecs/system.h"
#include "physics_engine/multibody.h"

namespace vernon {
namespace robotics {

/// \brief robot
class Robot : public ObjectGroup {
public:
    Robot(std::string name = "");

    int degreeOfFreedom() const { return skeleton_.degreeOfFreedom(); }
    int configLength() const;

    void addLink(const std::shared_ptr<physics::kinematics::Link> &link);
    void addJoint(const std::shared_ptr<physics::kinematics::Joint> &joint);
    void addActuator(const std::shared_ptr<physics::kinematics::Actuator> &actuator);
    void build();
    /// \brief state vector x which composed with q(configuration) and v(generalized velocity)
    void setStateVector(const Eigen::VectorXd &configuration, const Eigen::VectorXd &gv);

private:
    physics::kinematics::Skeleton skeleton_;
};

} // namespace robotics
} // namespace vernon
#endif

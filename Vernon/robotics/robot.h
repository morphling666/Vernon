#pragma once
#ifndef ROBOT_H
#define ROBOT_H

// #include "arch/ecs/system.h"
#include "physics_engine/multibody.h"

namespace Vernon {
namespace Robotics {

/// \brief robot
class Robot : public ObjectGroup {
public:
    Robot(std::string name = "");

    int degreeOfFreedom() const { return _skeleton.degreeOfFreedom(); }
    int configLength() const;

    void addLink(const std::shared_ptr<PhysicsEngine::Kinematics::Link> &link);
    void addJoint(const std::shared_ptr<PhysicsEngine::Kinematics::Joint> &joint);
    void build();
    PhysicsEngine::MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>> *build_skeleton();
    /// \brief state vector x which composed with q(configuration) and v(generalized velocity)
    void setStateVector(const Eigen::VectorXd &configuration, const Eigen::VectorXd &gv);

private:
    PhysicsEngine::Kinematics::Skeleton _skeleton;
};

} // namespace Robotics
} // namespace Vernon
#endif

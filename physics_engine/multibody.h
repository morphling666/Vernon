#pragma once
#ifndef MULTIBODY_H
#define MULTIBODY_H

//#include "math/symbolic/symbolic.h"
#include "kinematics/joint.h"

namespace Vernon {
namespace PhysicsEngine {
class MultiBody {
public:
    MultiBody(Kinematics::Skeleton *skeleton = nullptr);
    void setForce(const std::string &joint_name, const Eigen::Vector3f &force);
    void setTorque(const std::string &joint_name, const Eigen::Vector3f &torque);
    void step(float delta_t);

protected:
    Kinematics::Skeleton *_skeleton;
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif
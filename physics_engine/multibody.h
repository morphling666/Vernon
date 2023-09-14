#pragma once
#ifndef MULTIBODY_H
#define MULTIBODY_H

#include "kinematics/joint.h"
#include "math/latex.h"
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
    Eigen::VectorXs q;
    Symbolic::Expression kinematic_energy;
    Symbolic::Expression potential_energy;
    Symbolic::TransformTreeSystem<Symbolic::Expression> system;
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif
#pragma once
#ifndef MULTIBODY_H
#define MULTIBODY_H

//#include "math/symbolic/symbolic.h"
#include "kinematics/joint.h"

namespace Vernon {
namespace PhysicsEngine {

struct JointParam {
    JointParam(int DoF = 0) {
        Xj.setZero();
        vj.setZero();
        cj.setZero();
        Si.resize(6, DoF);
        Ti.resize(6, 6 - DoF);
        Si.setZero();
        Ti.setZero();
    }
    Eigen::Matrix<float, 6, 6> Xj;
    Eigen::Vector<float, 6> vj;
    Eigen::Vector<float, 6> cj;
    Eigen::MatrixXf Si;
    Eigen::MatrixXf Ti;
};
class MultiBody {
public:
    MultiBody(Kinematics::Skeleton *skeleton = nullptr);
    void setSkeleton(Kinematics::Skeleton *skeleton);
    Kinematics::Skeleton *skeleton() { return _skeleton; }
    Eigen::VectorXf &jointPosition() { return joint_position; }
    Eigen::VectorXf &jointVelocity() { return joint_velocity; }
    Eigen::VectorXf &jointForce() { return joint_force; }
    Eigen::VectorXf inverseKinematics(const Eigen::VectorXf &q_dot_dot, const Eigen::VectorXf &q_dot,
                                      const Eigen::VectorXf &q);
    Eigen::VectorXf forwardKinematics(const Eigen::VectorXf &tau, const Eigen::VectorXf &q_dot,
                                      const Eigen::VectorXf &q);
    Eigen::VectorXf articulatedBodyForwardKinematics(const Eigen::VectorXf &tau, const Eigen::VectorXf &q_dot,
                                                     const Eigen::VectorXf &q);
    void setForce(const std::string &joint_name, const Eigen::VectorXf &force);
    void step(float delta_t);
    void updateConfiguration(const Eigen::VectorXf &q);

protected:
    JointParam calcJointParam(int joint_id, const Eigen::VectorXf &q, const Eigen::VectorXf &q_dot);
    Eigen::MatrixXf calcH(const Eigen::VectorXf &q_dot, const Eigen::VectorXf &q);
    Kinematics::Skeleton *_skeleton;
    std::unordered_map<int, Utils::Transform> origin_joint_transform;
    std::unordered_map<int, Utils::Transform> origin_link_transform;
    std::vector<int> joint_start_index;
    Eigen::VectorXf joint_position;
    Eigen::VectorXf joint_velocity;
    Eigen::VectorXf joint_accelerate;
    Eigen::VectorXf joint_force;
    std::vector<Eigen::Matrix<float, 6, 6>> I;
    std::vector<Eigen::Matrix<float, 6, 6>> XT;
    // X[i][j] indicate motion vector sptial transform i to j
    std::vector<std::vector<Eigen::Matrix<float, 6, 6>>> X;
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif
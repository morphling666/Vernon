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
    Eigen::VectorXf inverseKinematics(Eigen::VectorXf &q_dot_dot, Eigen::VectorXf &q_dot, Eigen::VectorXf &q);
    Eigen::VectorXf forwardKinematics(Eigen::VectorXf &tau, Eigen::VectorXf &q_dot_dot, Eigen::VectorXf &q_dot,
                                      Eigen::VectorXf &q);
    void setForce(const std::string &joint_name, const Eigen::Vector3f &force);
    void setTorque(const std::string &joint_name, const Eigen::Vector3f &torque);
    void step(float delta_t);

protected:
    JointParam calcJointParam(int joint_id, const Eigen::VectorXf &q, const Eigen::VectorXf &q_dot);
    Eigen::MatrixXf calcH();
    Kinematics::Skeleton *_skeleton;
    std::vector<int> joint_start_index;
    Eigen::VectorXf joint_position;
    Eigen::VectorXf joint_velocity;
    Eigen::VectorXf joint_accelerate;
    Eigen::VectorXf joint_force;

    std::vector<Eigen::Vector<float, 6>> v;
    std::vector<Eigen::Vector<float, 6>> a;
    std::vector<Eigen::Vector<float, 6>> f;
    std::vector<Eigen::Matrix<float, 6, 6>> I;
    std::vector<Eigen::Matrix<float, 6, 6>> Ic;
    // extern force
    std::vector<Eigen::Vector<float, 6>> fx;
    std::vector<Eigen::Matrix<float, 6, 6>> XT;
    // X[i][j] indicate motion vector sptial transform i to j
    std::vector<std::vector<Eigen::Matrix<float, 6, 6>>> X;
    // X*[i][j] indicate force vector sptial transform i to j
    // std::vector<std::vector<Eigen::Matrix<float, 6, 6>>> X_star;
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif
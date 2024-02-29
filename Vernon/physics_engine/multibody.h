#pragma once
#ifndef MULTIBODY_H
#define MULTIBODY_H

//#include "math/symbolic/symbolic.h"
#include "kinematics/skeleton.h"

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
    void collisionDetection();
    void collisionResponse(const Eigen::VectorXf &q_dot_dot, const Eigen::VectorXf &q_dot, const Eigen::VectorXf &q);
    void initializeState();
    // Render::CustomedRenderPass render_pass;
protected:
    JointParam calcJointParam(int joint_id, const Eigen::VectorXf &q, const Eigen::VectorXf &q_dot);
    Eigen::MatrixXf calcH(const Eigen::VectorXf &q_dot, const Eigen::VectorXf &q);
    Kinematics::Skeleton *_skeleton;
    std::unordered_map<int, Utils::Transformf> origin_joint_transform;
    std::unordered_map<int, Utils::Transformf> origin_link_transform;
    std::vector<int> joint_start_index;
    // configuration space
    // q
    Eigen::VectorXf joint_position;
    // q_dot
    Eigen::VectorXf joint_velocity;
    // q_dot_dot
    Eigen::VectorXf joint_accelerate;
    // tau
    Eigen::VectorXf joint_force;
    // external force
    std::vector<Eigen::Vector<float, 6>> external_force;
    // motion vector
    // accelerate
    std::vector<Eigen::Vector<float, 6>> joint_acc;
    // velocity
    std::vector<Eigen::Vector<float, 6>> joint_vel;

    std::vector<Eigen::Matrix<float, 6, 6>> I;
    std::vector<Eigen::Matrix<float, 6, 6>> XT;
    // X[i][j] indicate motion vector sptial transform i to j
    std::vector<std::vector<Eigen::Matrix<float, 6, 6>>> X;
    // 6 x dot matrix
    std::vector<Eigen::MatrixXf> J;
    // 6 x dot matrix
    std::vector<Eigen::MatrixXf> J_dot;
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif
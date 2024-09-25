#pragma once
#ifndef MULTIBODY_IMPL_H
#define MULTIBODY_IMPL_H

#include "kinematics/skeleton.h"
#include "robotics/controller/pid_controller.h"
#include "spatial_algebra.hpp"

#include <chrono>
#include <typeindex>
#include <unsupported/Eigen/AutoDiff>

namespace Vernon {
namespace PhysicsEngine {

struct JointForce {
    // joint force = jacobi^T lambda
    Eigen::VectorXd lambda;
    Eigen::MatrixXd jacobi;
};

/// \dot{q} = Gu
/// rigid body q = [x^T theta^T], theta is the orient quaternion
/// \dot{theta} = \frac{1}{2} w theta
/// kinematic map G = \begin{bmatrix}
///                     I_{3} & 0 \\
///                     0 &  Q / 2 \\
///                   \end{bmatrix}
/// rigid body u = [v^T w^T]
/// particle q = [x^T] because particle doesn't need
class MultiBodyMaximalCoordinates {
public:
    MultiBodyMaximalCoordinates() {}
    void step(double delta_t);

protected:
    Eigen::MatrixXd constraintJacobi(Kinematics::Joint *joint, Geometry::Object *parent, Geometry::Object *child) const;
    // used for asign joint constraint
    std::vector<Kinematics::Joint *> joints;
    // lambda
    std::unordered_map<Kinematics::Joint *, JointForce> joint_force;
    // std::vector<Kinematics::Link *> links;
    std::vector<Geometry::Object *> objects;
    std::unordered_map<int, int> pos_offset;
    // compact of v and w, particle has only v
    Eigen::VectorXd u;
    Eigen::MatrixXd M;
    Eigen::MatrixXd H;
    Eigen::VectorXd F;
    Eigen::VectorXd C;
    Scene *scene;
};

/// \brief joint parameterize, vJ = S \dot{q} + sigma
struct JointParameter {
    JointParameter(int DoF = 0) {
        XJ.setZero();
        vJ.setZero();
        cJ.setZero();
        S.resize(6, DoF);
        T.resize(6, 6 - DoF);
        S.setZero();
        T.setZero();
        sigma.setZero();
    }
    static JointParameter calcJointParam(Kinematics::Joint *joint, const Eigen::VectorXd &q,
                                         const Eigen::VectorXd &q_dot);
    SpatialMatrixd XJ;
    MotionVectord vJ;
    MotionVectord cJ;
    // bias velocity
    MotionVectord sigma;
    // motion subspace, S in M6
    Eigen::MatrixXd S;
    // complement of motion subspace, T \in F6
    Eigen::MatrixXd T;
};

/// \brief contact force is ortho to contact plane normal (\vec{n})
/// when C_n(q) = n^T (C_a(q) - C_b(q)) = 0, contact force may exist
/// 0 <= lambda_n \bot C_n >= 0
/// partial{C_n(q)} / partial{q} = n^T (J_a(q) - J_b(q))
/// f_n = (J_a - J_b)^T n lambda_n
struct ContactConstraint {
    size_t contactNum() const { return lambda.size(); }
    // lambda_n [c x 1]
    Eigen::VectorXd lambda;
    // J_n = n^T (J_a - J_b) = [c x DoF]
    Eigen::MatrixXd jacobi;
    // normal vectors [c x 6]
    Eigen::MatrixXd normal;
};

/// \brief friction force is direction is oppose with tagent velocity v_f
/// friction should satisfy maximum disspation:
/// argmin{lambda_f}: \dot{q}^T D lambda_f
/// subject to: |lambda_f| <= \mu lambda_n
/// f_t = J_t^T lambda_t
struct FrictionConstraint {
    size_t contactNum() const { return lambda.size() / 2; }
    // lambda_f [2 * c x 1]
    Eigen::VectorXd lambda;
    // transform matrix T [DoF x 3] transform tangent vector to generalized coordinate
    // each jacobi D = T [d1 d2], [Dof x 2]
    // total jacobi J_f is pack D^T in vertical [2 * c x DoF]
    Eigen::MatrixXd jacobi;
    // [d1, d2] [6 x 2 * c]
    Eigen::MatrixXd tangent;
};

struct ContactFrictionConstraint {
    size_t paramNum() const {
        // contact + friction:
        // contact_num + 2 * contact_num
        return 3 * contact.lambda.size();
    }
    size_t contactNum() const { return contact.lambda.size(); }
    ContactConstraint contact;
    FrictionConstraint friction;
    // \mu friction coeff [c x 1]
    Eigen::VectorXd mu;
};

/// \brief joint force is to make multibody satisfy q_min <= q <= q_max
/// upper case: upper(q) = q_max - q >= 0, lambda_upper exist when q_max - q = 0
/// 0 <= lambda_upper \bot upper(q) >= 0
/// f_upper = J_upper^T *  lambda_upper
/// lower case: lower(q) = q - q_min >= 0, lambda_lower exist when q - q_min = 0
/// 0 <= lambda_lower \bot lower(q) >= 0
/// f_lower = J_lower^T *  lambda_lower
struct JointLimitConstraint {
    size_t lowerLimitNum() const { return lambda_lower.size(); }
    size_t upperLimitNum() const { return lambda_upper.size(); }
    // lambda_lower [limit x 1]
    Eigen::VectorXd lambda_lower;
    // J_lower, [limit x DoF]
    Eigen::MatrixXd jacobi_lower;
    // lambda_upper [limit x 1]
    Eigen::VectorXd lambda_upper;
    // J_upper, [limit x DoF]
    Eigen::MatrixXd jacobi_upper;
};

template <typename... ConstraintT> class Constraints {
    using ConstraintIter = typename std::vector<std::variant<ConstraintT...>>::iterator;
    using ConstraintConstIter = typename std::vector<std::variant<ConstraintT...>>::const_iterator;

public:
    template <typename T> void appendConstraint(const T &constraint) { constraints.emplace_back(constraint); }
    size_t size() const { return constraints.size(); }
    /// \brief return constraint num (Jacobi rows)
    template <typename ConstraintNumFunc> size_t constraintNum(ConstraintNumFunc &&func) const {
        size_t num = 0;
        for (auto &constraint : constraints) {
            num += std::forward<ConstraintNumFunc>(func)(constraint);
        }
        return num;
    }
    ConstraintIter begin() { return constraints.begin(); }
    ConstraintConstIter end() { return constraints.end(); }
    ConstraintConstIter begin() const { return constraints.begin(); }
    ConstraintConstIter end() const { return constraints.end(); }
    void clear() { constraints.clear(); }

private:
    std::vector<std::variant<ConstraintT...>> constraints;
};

using AutoDiffScalarXd = Eigen::AutoDiffScalar<Eigen::VectorXd>;
using AutoDiffVectord = Eigen::VectorX<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
using AutoDiffMatrixd = Eigen::MatrixX<Eigen::AutoDiffScalar<Eigen::VectorXd>>;

using AutoDiffMotionVectord = MotionVector<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
using AutoDiffForceVectord = ForceVector<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
using AutoDiffSpatialMatrixd = SpatialMatrix<Eigen::AutoDiffScalar<Eigen::VectorXd>>;

class MultibodyMinimalCoordinates {
public:
    MultibodyMinimalCoordinates(Kinematics::Skeleton *skeleton = nullptr);
    void setSkeleton(Kinematics::Skeleton *skeleton);
    void initializeState();

    Eigen::VectorXd inverseKinematics(const Eigen::VectorXd &q_dot_dot, const Eigen::VectorXd &q_dot,
                                      const Eigen::VectorXd &q);
    Eigen::VectorXd forwardKinematics(const Eigen::VectorXd &tau, const Eigen::VectorXd &q_dot,
                                      const Eigen::VectorXd &q);

    Eigen::VectorXd &generalizedPosition() { return generalized_position; }
    Eigen::VectorXd &generalizedVelocity() { return generalized_velocity; }
    Eigen::VectorXd &generalizedForce() { return generalized_force; }

    void setForce(const std::string &joint_name, const Eigen::VectorXd &force);
    void step(double delta_t);
    void updateConfiguration(const Eigen::VectorXd &q);
    AutoDiffVectord FK(const AutoDiffVectord &tau, const AutoDiffVectord &q_dot, const AutoDiffVectord &q);
    void getAB();

private:
    void constraintDetect();
    /// \brief update Jacobi, spatial_velocity, M and C matrix from generailized position and velocity
    void updateCurrentState();
    // nonsmoothNewton method functions
    // siggraph 19: Non-smooth Newton Methods for Deformable Multi-body Dynamics
    Eigen::VectorXd nonsmoothNewton(double delta_t);
    Eigen::MatrixXd calcConstraintMatrix();
    JointParameter calcJointParam(int joint_id, const Eigen::VectorXd &q, const Eigen::VectorXd &q_dot);
    Eigen::MatrixXd calcH(const Eigen::VectorXd &q_dot, const Eigen::VectorXd &q);
    Kinematics::Skeleton *_skeleton;
    std::vector<Kinematics::Joint *> joints;

    Eigen::VectorXd Coris;
    Eigen::MatrixXd Mass;

    std::vector<Kinematics::Link *> links;
    std::vector<int> joint_start_index;
    // spatial transform, X[i][j] indicate motion vector transform from frame i to frame j
    std::vector<std::vector<SpatialMatrixd>> X;
    std::vector<SpatialMatrixd> XT;
    // fx[i]
    std::vector<ForceVectord> external_force;
    // I[i]
    std::vector<SpatialMatrixd> spatial_inertia;
    // v[i]
    std::vector<MotionVectord> spatial_velocity;
    // a[i]
    std::vector<MotionVectord> spatial_accelerate;
    // f[i]
    std::vector<ForceVectord> spatial_force;
    // q
    Eigen::VectorXd generalized_position;
    // q_dot
    Eigen::VectorXd generalized_velocity;
    // q_dot_dot
    Eigen::VectorXd generalized_accelerate;
    // tau
    Eigen::VectorXd generalized_force;
    // Jacobi, v[i] = J[i] \dot{q}
    std::vector<Eigen::MatrixXd> Jacobi;

    Constraints<ContactFrictionConstraint, JointLimitConstraint> constraints;
    // test controller
    std::unique_ptr<Controller::PidController> pid;
};

using MultiBody = MultibodyMinimalCoordinates;

} // namespace PhysicsEngine
} // namespace Vernon

// extern template class Vernon::PhysicsEngine::MultibodyMinimalCoordinates<double>;
// extern template class Vernon::PhysicsEngine::MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<double>>;

#endif
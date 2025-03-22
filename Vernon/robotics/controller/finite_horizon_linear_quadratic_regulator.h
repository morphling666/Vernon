#ifndef VERNON_FINITE_HORIZON_LINEAR_QUADRATIC_REGULATOR_H
#define VERNON_FINITE_HORIZON_LINEAR_QUADRATIC_REGULATOR_H

#include <Eigen/Dense>
#include <Eigen/Eigen>
#include <tuple>

namespace vernon {
namespace robotics {

struct FiniteHorizonLinearQuadraticRegulatorResult {
    std::vector<Eigen::MatrixXd> P;
    std::vector<Eigen::MatrixXd> K;
};

/// \brief use the Riccati recursion to calculate the cost to go quadratic matrix P and
/// optimal control gain K at every time step. Return these as a vector of matrices,
/// where P_k = P[k], and K_k = K[k]
FiniteHorizonLinearQuadraticRegulatorResult discreteTimeFiniteHorizonLinearQuadraticRegulator(
    const Eigen::Ref<const Eigen::MatrixXd> &A, const Eigen::Ref<const Eigen::MatrixXd> &B,
    const Eigen::Ref<const Eigen::MatrixXd> &Q, const Eigen::Ref<const Eigen::MatrixXd> &R,
    const Eigen::Ref<const Eigen::MatrixXd> &Qf, int steps);

/// \brief use the Riccati recursion to calculate the cost to go quadratic matrix P and
/// optimal control gain K at every time step with TVLQR. Return these as a vector of matrices,
/// where P_k = P[k], and K_k = K[k]
FiniteHorizonLinearQuadraticRegulatorResult discreteTimeVaryLinearQuadraticRegulator(
    const std::vector<Eigen::MatrixXd> &A_list, const std::vector<Eigen::MatrixXd> &B_list,
    const Eigen::Ref<const Eigen::MatrixXd> &Q, const Eigen::Ref<const Eigen::MatrixXd> &R,
    const Eigen::Ref<const Eigen::MatrixXd> &Qf, int steps);

} // namespace robotics
} // namespace vernon

#endif
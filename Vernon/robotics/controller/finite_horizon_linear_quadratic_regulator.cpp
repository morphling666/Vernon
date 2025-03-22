#include "finite_horizon_linear_quadratic_regulator.h"

namespace vernon {
namespace robotics {

FiniteHorizonLinearQuadraticRegulatorResult discreteTimeFiniteHorizonLinearQuadraticRegulator(
    const Eigen::Ref<const Eigen::MatrixXd> &A, const Eigen::Ref<const Eigen::MatrixXd> &B,
    const Eigen::Ref<const Eigen::MatrixXd> &Q, const Eigen::Ref<const Eigen::MatrixXd> &R,
    const Eigen::Ref<const Eigen::MatrixXd> &Qf, int steps) {
    FiniteHorizonLinearQuadraticRegulatorResult result;

    // instantiate S and K
    result.P.resize(steps);
    result.K.resize(steps - 1);

    // initialize S[N] with Qf
    result.P[steps - 1] = Qf;

    for (int i = steps - 2; i >= 0; i--) {
        result.K[i] = (R + B.transpose() * result.P[i + 1] * B).inverse() * B.transpose() * result.P[i + 1] * A;
        result.P[i] = Q + A.transpose() * result.P[i + 1] * A - A.transpose() * result.P[i + 1] * B * result.K[i];
    }
    return result;
}

FiniteHorizonLinearQuadraticRegulatorResult discreteTimeVaryLinearQuadraticRegulator(
    const std::vector<Eigen::MatrixXd> &A_list, const std::vector<Eigen::MatrixXd> &B_list,
    const Eigen::Ref<const Eigen::MatrixXd> &Q, const Eigen::Ref<const Eigen::MatrixXd> &R,
    const Eigen::Ref<const Eigen::MatrixXd> &Qf, int steps) {
    FiniteHorizonLinearQuadraticRegulatorResult result;

    // instantiate P and K
    result.P.resize(steps);
    result.K.resize(steps - 1);

    // initialize P[N] with Qf
    result.P[steps - 1] = Qf;

    for (int i = steps - 2; i >= 0; i--) {
        const Eigen::MatrixXd &A = A_list[i];
        const Eigen::MatrixXd &B = B_list[i];
        result.K[i] = (R + B.transpose() * result.P[i + 1] * B).inverse() * B.transpose() * result.P[i + 1] * A;
        result.P[i] = Q + A.transpose() * result.P[i + 1] * A - A.transpose() * result.P[i + 1] * B * result.K[i];
    }
    return result;
}

} // namespace robotics
} // namespace vernon
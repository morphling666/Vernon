#ifndef LINEAR_QUADRATIC_REGULATOR_H
#define LINEAR_QUADRATIC_REGULATOR_H

#include <eigen3/Eigen/Eigen>

namespace Vernon {
namespace Robotics {
namespace Controller {

class ControllerBase {
public:
    ControllerBase() {}
};

/// Computes the optimal feedback controller, u=-Kx, and the optimal
/// cost-to-go J = x'Sx for the problem:
///
///   @f[ \min_u \int_0^\infty x'Qx + u'Ru + 2x'Nu dt @f]
///   @f[ \dot{x} = Ax + Bu @f]
///   @f[ Fx = 0 @f]
///
class LinearQuadraticRegulator : public ControllerBase {
public:
    /// @param A The state-space dynamics matrix of size num_states x num_states.
    /// @param B The state-space input matrix of size num_states x num_inputs.
    /// @param Q A symmetric positive semi-definite cost matrix of size num_states x
    /// num_states.
    /// @param R A symmetric positive definite cost matrix of size num_inputs x
    /// num_inputs.
    /// @param N A cost matrix of size num_states x num_inputs. If N.rows() == 0, N
    /// will be treated as a num_states x num_inputs zero matrix.
    /// @param F A constraint matrix of size num_constraints x num_states. rank(F)
    /// must be < num_states. If F.rows() == 0, F will be treated as a 0 x
    /// num_states zero matrix.
    /// @returns A structure that contains the optimal feedback gain K and the
    /// quadratic cost term S. The optimal feedback control is u = -Kx;
    LinearQuadraticRegulator(const Eigen::Ref<const Eigen::MatrixXd> &A, const Eigen::Ref<const Eigen::MatrixXd> &B,
                             const Eigen::Ref<const Eigen::MatrixXd> &Q, const Eigen::Ref<const Eigen::MatrixXd> &R,
                             const Eigen::Ref<const Eigen::MatrixXd> &N = Eigen::Matrix<double, 0, 0>::Zero(),
                             const Eigen::Ref<const Eigen::MatrixXd> &F = Eigen::Matrix<double, 0, 0>::Zero());
    void DiscreteTimeLinearQuadraticRegulator(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                              const Eigen::Ref<const Eigen::MatrixXd> &B,
                                              const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                              const Eigen::Ref<const Eigen::MatrixXd> &R);
    Eigen::MatrixXd getK() const { return K; }
    Eigen::MatrixXd getS() const { return S; }

private:
    Eigen::MatrixXd DiscreteAlgebraicRiccatiEquation(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                                     const Eigen::Ref<const Eigen::MatrixXd> &B,
                                                     const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                     const Eigen::Ref<const Eigen::MatrixXd> &R);
    Eigen::MatrixXd DiscreteAlgebraicRiccatiEquation(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                                     const Eigen::Ref<const Eigen::MatrixXd> &B,
                                                     const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                     const Eigen::Ref<const Eigen::MatrixXd> &R,
                                                     const Eigen::Ref<const Eigen::MatrixXd> &N);

    Eigen::MatrixXd ContinuousAlgebraicRiccatiEquation(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                                       const Eigen::Ref<const Eigen::MatrixXd> &B,
                                                       const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                       const Eigen::Ref<const Eigen::MatrixXd> &R);

    /// This is functionally the same as
    /// ContinuousAlgebraicRiccatiEquation(A, B, Q, R).
    /// The Cholesky decomposition of R is passed in instead of R.
    Eigen::MatrixXd ContinuousAlgebraicRiccatiEquation(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                                       const Eigen::Ref<const Eigen::MatrixXd> &B,
                                                       const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                       const Eigen::LLT<Eigen::MatrixXd> &R_cholesky);

    Eigen::MatrixXd K;
    Eigen::MatrixXd S;
};

} // namespace Controller
} // namespace Robotics
} // namespace Vernon

#endif
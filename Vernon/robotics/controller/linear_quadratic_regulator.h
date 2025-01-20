#ifndef LINEAR_QUADRATIC_REGULATOR_H
#define LINEAR_QUADRATIC_REGULATOR_H

#include "physics_engine/multibody.h"
#include <Eigen/Eigen>

namespace Vernon {
namespace Robotics {
// namespace Controller {
//
// class ControllerBase {
// public:
//    ControllerBase() {}
//};

/// Computes the optimal feedback controller, u=-Kx, and the optimal
/// cost-to-go J = x'Sx for the problem:
///
///   @f[ \min_u \int_0^\infty x'Qx + u'Ru + 2x'Nu dt @f]
///   @f[ \dot{x} = Ax + Bu @f]
///   @f[ Fx = 0 @f]
///
class LinearQuadraticRegulator {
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
    LinearQuadraticRegulator();
    void CalLinearQuadraticRegulator(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                     const Eigen::Ref<const Eigen::MatrixXd> &B,
                                     const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                     const Eigen::Ref<const Eigen::MatrixXd> &R,
                                     const Eigen::Ref<const Eigen::MatrixXd> &N = Eigen::Matrix<double, 0, 0>::Zero(),
                                     const Eigen::Ref<const Eigen::MatrixXd> &F = Eigen::Matrix<double, 0, 0>::Zero());
    void CalDiscreteTimeLinearQuadraticRegulator(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                                 const Eigen::Ref<const Eigen::MatrixXd> &B,
                                                 const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                 const Eigen::Ref<const Eigen::MatrixXd> &R);
    void step(const Eigen::VectorXd &targetPosition);

    Eigen::MatrixXd getK() const { return K; }
    Eigen::MatrixXd getS() const { return S; }

    void setMultibody(PhysicsEngine::MultiBody *multibody,
                      const Eigen::Ref<const Eigen::MatrixXd> &Q_f = Eigen::Matrix<double, 0, 0>::Zero(),
                      const Eigen::Ref<const Eigen::MatrixXd> &R_f = Eigen::Matrix<double, 0, 0>::Zero());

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
    Eigen::MatrixXd Q;
    Eigen::MatrixXd R;

    Eigen::MatrixXd K;
    Eigen::MatrixXd S;

    PhysicsEngine::MultiBody *_multibody;
};

} // namespace Robotics
} // namespace Vernon

#endif
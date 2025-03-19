#ifndef LINEAR_QUADRATIC_REGULATOR_H
#define LINEAR_QUADRATIC_REGULATOR_H

#include "physics_engine/multibody.h"
#include <Eigen/Dense>
#include <Eigen/Eigen>
#include <tuple>

namespace vernon {
namespace robotics {

/// \brief descretize x_dot=Ac*x+Bc*u
/// \return Ad and Bd which satisfy x[n+1]=Ad*x[n]+Bd*u[n]
std::pair<Eigen::MatrixXd, Eigen::MatrixXd> zeroOrderHold(const Eigen::MatrixXd &Ac, const Eigen::MatrixXd &Bc,
                                                          double dt);

template <typename T> class AffineSystem {
public:
    explicit AffineSystem(T *affine_system) : _system(affine_system) {}

    /// \brief First-order Taylor expansion to get 'x_dot = Ax + Bu', generates A and B
    void linearize() {
        // linearize() should return a tuple
        std::tie(_A, _B) = _system->linearize();
    }

    const Eigen::MatrixXd &getA() const { return _A; }
    const Eigen::MatrixXd &getB() const { return _B; }

    /// \brief Getter for the underlying system.
    T *getSystem() { return _system; }

private:
    T *_system{nullptr};
    Eigen::MatrixXd _A;
    Eigen::MatrixXd _B;
};

/// Computes the optimal feedback controller, u=-Kx, and the optimal
/// cost-to-go J = x'Sx for the problem:
///
///   @f[ \min_u \int_0^\infty x'Qx + u'Ru + 2x'Nu dt @f]
///   @f[ \dot{x} = Ax + Bu @f]
///   @f[ Fx = 0 @f]
///
template <typename T> class LinearQuadraticRegulator {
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
    LinearQuadraticRegulator(T *affine_system) : affine_system(affine_system) {}
    void calLinearQuadraticRegulator(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                     const Eigen::Ref<const Eigen::MatrixXd> &B,
                                     const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                     const Eigen::Ref<const Eigen::MatrixXd> &R,
                                     const Eigen::Ref<const Eigen::MatrixXd> &N = Eigen::Matrix<double, 0, 0>::Zero(),
                                     const Eigen::Ref<const Eigen::MatrixXd> &F = Eigen::Matrix<double, 0, 0>::Zero());
    void calDiscreteTimeLinearQuadraticRegulator(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                                 const Eigen::Ref<const Eigen::MatrixXd> &B,
                                                 const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                 const Eigen::Ref<const Eigen::MatrixXd> &R);
    void step();

    Eigen::MatrixXd getK() const { return K; }
    Eigen::MatrixXd getS() const { return S; }

    void setAffineSystem(const Eigen::Ref<const Eigen::MatrixXd> &Q_f = Eigen::Matrix<double, 0, 0>::Zero(),
                         const Eigen::Ref<const Eigen::MatrixXd> &R_f = Eigen::Matrix<double, 0, 0>::Zero());

    void setTargetPosition(const Eigen::VectorXd &targetPosition = Eigen::VectorXd::Zero(0));

private:
    Eigen::MatrixXd discreteAlgebraicRiccatiEquation(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                                     const Eigen::Ref<const Eigen::MatrixXd> &B,
                                                     const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                     const Eigen::Ref<const Eigen::MatrixXd> &R);
    Eigen::MatrixXd discreteAlgebraicRiccatiEquation(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                                     const Eigen::Ref<const Eigen::MatrixXd> &B,
                                                     const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                     const Eigen::Ref<const Eigen::MatrixXd> &R,
                                                     const Eigen::Ref<const Eigen::MatrixXd> &N);

    Eigen::MatrixXd continuousAlgebraicRiccatiEquation(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                                       const Eigen::Ref<const Eigen::MatrixXd> &B,
                                                       const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                       const Eigen::Ref<const Eigen::MatrixXd> &R);

    /// This is functionally the same as
    /// ContinuousAlgebraicRiccatiEquation(A, B, Q, R).
    /// The Cholesky decomposition of R is passed in instead of R.
    Eigen::MatrixXd continuousAlgebraicRiccatiEquation(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                                       const Eigen::Ref<const Eigen::MatrixXd> &B,
                                                       const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                       const Eigen::LLT<Eigen::MatrixXd> &R_cholesky);
    Eigen::MatrixXd Q;
    Eigen::MatrixXd R;

    Eigen::MatrixXd K;
    Eigen::MatrixXd S;

    Eigen::VectorXd target_position;

    T *orig_system;
    AffineSystem<T> affine_system;
};

} // namespace robotics
} // namespace vernon

#endif
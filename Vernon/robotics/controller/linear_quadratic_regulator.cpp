#include "linear_quadratic_regulator.h"
#include "logger/logger.h"
#include "utils/common.hpp"
#include <iostream>
#include <optional>
#include <unsupported/Eigen/MatrixFunctions>

using namespace vernon::physics;

namespace vernon {
namespace robotics {

std::pair<Eigen::MatrixXd, Eigen::MatrixXd> zeroOrderHold(const Eigen::MatrixXd &Ac, const Eigen::MatrixXd &Bc,
                                                          double dt) {
    int x_size = Ac.cols();
    int u_size = Bc.cols();
    // x_dot = Ac*x + Bc*u
    // assume u is hold with u[n] in time [T, T+dt]
    // x_dot = Ac*x + Bc*u[n]
    // u_dot = 0
    // [x_dot] = [Ac  Bc][ x  ]
    // [  0  ]   [0   0 ][u[n]]
    // X_dot = A*X
    // X = C*e^{A*t},  C is constant
    // because of X(t) = X_T, t = T
    // X_T = [x[n]]
    //       [u[n]]
    // X(t) = e^{A*(t-T)}*X_T
    // X(t+dt) = e^{A*dt}*X_T
    // [x[n+1]] = e^{A*dt} * [x[n]]
    // [u[n+1]]              [u[n]]
    // [x[n+1]] = [ Ad   Bd ][x[n]]
    // [u[n+1]]   [ 0    I  ][u[n]]
    // x[n+1] = Ad*x[n] + Bd*u[n]
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(x_size + u_size, x_size + u_size);
    A.block(0, 0, x_size, x_size) = Ac;
    A.block(0, x_size, x_size, u_size) = Bc;
    // eigen function
    Eigen::MatrixXd eAt = (A * dt).exp();
    // 2nd-order tayler
    // Eigen::MatrixXd I = Eigen::MatrixXd::Identity(x_size + u_size, x_size + u_size);
    // Eigen::MatrixXd eAt = I + A * dt + A * A * dt * dt / 2;
    // 3rd-order tayler
    // Eigen::MatrixXd eAt = I + A * dt + A * A * dt * dt / 2 + A * A * A * dt * dt * dt / 6;
    return {eAt.block(0, 0, x_size, x_size), eAt.block(0, x_size, x_size, u_size)};
}

// Compute the kernel of a matrix F, returns P such that the rows of P are the
// basis for the null-space of F, namely PPᵀ = I and PFᵀ = 0
// matrix factorization methods.
Eigen::MatrixXd computeKernel(const Eigen::Ref<const Eigen::MatrixXd> &F) {
    // Compute the null-space based on QR decomposition. If Fᵀ*S = [Q1 Q2][R; 0]
    // = Q1*R, then take P=Q2ᵀ, where S is the permutation matrix.
    Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr_F(F.transpose());
    if (qr_F.info() != Eigen::Success) {
        VERNON_PANIC("LinearQuadraticRegulator(): QR decomposition on F.transpose() "
                     "fails");
    }
    const Eigen::MatrixXd F_Q = qr_F.matrixQ();
    const int n = F.cols();
    const Eigen::MatrixXd P = F_Q.rightCols(n - qr_F.rank()).transpose();
    return P;
}

// template <typename T>
// void LinearQuadraticRegulator<T>::setAffineSystem(const Eigen::Ref<const Eigen::MatrixXd> &Q_f,
//                                                   const Eigen::Ref<const Eigen::MatrixXd> &R_f) {

//     orig_system = affine_system.getSystem();
//     if (Q_f.rows() == 0) {
//         int dof = orig_system->degreeOfFreedom();
//         Q = Eigen::MatrixXd::Zero(2 * dof, 2 * dof);
//         // Set the first 'dof' entries of the diagonal to 100
//         Q.diagonal().segment(0, dof).setConstant(100);
//         // Set the next 'dof' entries of the diagonal to 10
//         Q.diagonal().segment(dof, dof).setConstant(10);

//         // Eigen::Matrix2d R;
//         // R << 0.1, 0.1, 0.1, 0.1;
//         R = Eigen::MatrixXd::Zero(dof, dof);
//         R.diagonal().setConstant(0.1);
//     } else {
//         Q = Q_f;
//         R = R_f;
//     }
// }

// template <typename T>
// void LinearQuadraticRegulator<T>::setTargetPosition(const Eigen::VectorXd &input_target_position) {
//     // todo: a hack for the targetPosition
//     int dof = orig_system->degreeOfFreedom();
//     Eigen::VectorXd default_target_position(2 * dof);
//     default_target_position.setZero();
//     default_target_position[0] = -PI / 3;

//     target_position = default_target_position;
// }

LinearQuadraticRegulatorResult
linearQuadraticRegulator(const Eigen::Ref<const Eigen::MatrixXd> &A, const Eigen::Ref<const Eigen::MatrixXd> &B,
                         const Eigen::Ref<const Eigen::MatrixXd> &Q, const Eigen::Ref<const Eigen::MatrixXd> &R,
                         const Eigen::Ref<const Eigen::MatrixXd> &N, const Eigen::Ref<const Eigen::MatrixXd> &F) {
    Eigen::Index n = A.rows();
    Eigen::Index m = B.cols();

    LinearQuadraticRegulatorResult result;

    Eigen::LLT<Eigen::MatrixXd> R_cholesky(R);

    VERNON_EXPECT(R_cholesky.info() == Eigen::Success, "R must be positive definite");
    // The rows of P are the orthonormal basis for the null-space of F, namely PPᵀ
    // = I and PFᵀ = 0
    std::optional<Eigen::MatrixXd> P = std::nullopt;
    if (F.rows() != 0) {
        // P is the kernel of F.
        // We introduce projected state y, such that y = Px.
        // We form a new dynamical system
        // ẏ = PAPᵀy + PBu
        // If the original cost is
        // ∫ xᵀQx + uᵀRu
        // The cost in terms of y and u is
        // ∫ yᵀPQPᵀy + uᵀRu
        P = computeKernel(F);
    }

    if (N.rows() != 0) {
        // This is equivalent to the LQR problem of the following modified system
        // min ∫xᵀQ₁x + u̅ᵀRu̅
        // ẋ = A₁x + Bu̅
        // where u̅ = u + R⁻¹Nᵀx and Q₁=Q−NR⁻¹Nᵀ, A₁=A−BR⁻¹Nᵀ
        Eigen::MatrixXd Q1 = Q - N * R_cholesky.solve(N.transpose());
        Eigen::MatrixXd A1 = A - B * R_cholesky.solve(N.transpose());

        if (F.rows() == 0) {
            result.S = continuousAlgebraicRiccatiEquation(A1, B, Q1, R_cholesky);
            result.K = R_cholesky.solve(B.transpose() * result.S + N.transpose());
        } else {
            const Eigen::MatrixXd Sy = continuousAlgebraicRiccatiEquation((*P) * A1 * P->transpose(), (*P) * B,
                                                                          (*P) * Q1 * P->transpose(), R_cholesky);
            result.S = P->transpose() * Sy * (*P);
            // We know N_y = P*N
            // u = -R⁻¹(B_yᵀS_y + N_yᵀ)y
            //   = -R⁻¹(BᵀPᵀ * PSPᵀ + NᵀPᵀ)*Px
            //   = -R⁻¹(BᵀS+NᵀPᵀP)
            // Note that PᵀP != I since P is not full rank (although PPᵀ=I).
            result.K = R_cholesky.solve(B.transpose() * result.S + N.transpose() * P->transpose() * (*P));
        }
    } else {
        if (F.rows() == 0) {
            result.S = continuousAlgebraicRiccatiEquation(A, B, Q, R_cholesky);
        } else {
            result.S = P->transpose() *
                       continuousAlgebraicRiccatiEquation((*P) * A * P->transpose(), (*P) * B,
                                                          (*P) * Q * P->transpose(), R_cholesky) *
                       (*P);
        }
        result.K = R_cholesky.solve(B.transpose() * result.S);
    }
    return result;
}

LinearQuadraticRegulatorResult discreteTimeLinearQuadraticRegulator(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                                                    const Eigen::Ref<const Eigen::MatrixXd> &B,
                                                                    const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                                    const Eigen::Ref<const Eigen::MatrixXd> &R,
                                                                    const Eigen::Ref<const Eigen::MatrixXd> &N) {
    Eigen::Index n = A.rows();
    Eigen::Index m = B.cols();

    Eigen::LLT<Eigen::MatrixXd> R_cholesky(R);

    VERNON_EXPECT(R_cholesky.info() == Eigen::Success, "R must be positive definite");

    LinearQuadraticRegulatorResult result;

    if (N.rows() != 0) {
        Eigen::MatrixXd A1 = A - B * R_cholesky.solve(N.transpose());
        Eigen::MatrixXd Q1 = Q - N * R_cholesky.solve(N.transpose());
        result.S = discreteAlgebraicRiccatiEquation(A1, B, Q1, R);

        Eigen::MatrixXd tmp = B.transpose() * result.S * B + R;
        result.K = tmp.llt().solve(B.transpose() * result.S * A + N.transpose());
    } else {
        result.S = discreteAlgebraicRiccatiEquation(A, B, Q, R);

        Eigen::MatrixXd tmp = B.transpose() * result.S * B + R;
        result.K = tmp.llt().solve(B.transpose() * result.S * A);
    }

    return result;
}

// template <typename T> void LinearQuadraticRegulator<T>::step() {
//     int dof = orig_system->degreeOfFreedom();
//     Eigen::VectorXd lqr_force;
//     // Record the start time
//     // auto start_time = std::chrono::high_resolution_clock::now();
//     affine_system.linearize();
//     // Record the end time
//     // auto end_time = std::chrono::high_resolution_clock::now();
//     // Calculate the duration
//     // auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
//     // std::cout << "Execution time: " << duration.count() << " microseconds\n";

//     auto A = affine_system.getA();
//     auto B = affine_system.getB();
//     this->calLinearQuadraticRegulator(A, B, Q, R);

//     Eigen::VectorXd current_x(target_position.size());
//     current_x << orig_system->configurationState(), orig_system->generalizedVelocity();
//     Eigen::VectorXd delta_x = current_x - target_position;

//     // auto uD = -(B.transpose() * B).inverse() * B.transpose() * A;
//     // directly use ik to get tau of steady state
//     Eigen::VectorXd zero_q_dot_dot(dof);
//     zero_q_dot_dot.setZero();
//     auto uD =
//         orig_system
//             ->inverseKinematics(zero_q_dot_dot, target_position.segment(dof, dof), target_position.segment(0, dof))
//             .tau;

//     lqr_force = uD - K * delta_x;

//     // std::cout << "currentlqrforce: " << lqr_force << std::endl;
//     orig_system->generalizedForce() = lqr_force;
// }

void check_stabilizable(const Eigen::Ref<const Eigen::MatrixXd> &A, const Eigen::Ref<const Eigen::MatrixXd> &B) {
    // This function checks if (A,B) is a stabilizable pair.
    // (A,B) is stabilizable if and only if the uncontrollable eigenvalues of
    // A, if any, have absolute values less than one, where an eigenvalue is
    // uncontrollable if Rank[lambda * I - A, B] < n.
    int n = B.rows(), m = B.cols();
    Eigen::EigenSolver<Eigen::MatrixXd> es(A);
    for (int i = 0; i < n; i++) {
        if (es.eigenvalues()[i].real() * es.eigenvalues()[i].real() +
                es.eigenvalues()[i].imag() * es.eigenvalues()[i].imag() <
            1)
            continue;
        Eigen::MatrixXcd E(n, n + m);
        E << es.eigenvalues()[i] * Eigen::MatrixXcd::Identity(n, n) - A, B;
        Eigen::ColPivHouseholderQR<Eigen::MatrixXcd> qr(E);
    }
}
void check_detectable(const Eigen::Ref<const Eigen::MatrixXd> &A, const Eigen::Ref<const Eigen::MatrixXd> &Q) {
    // This function check if (A,C) is a detectable pair, where Q = C' * C.
    // (A,C) is detectable if and only if the unobservable eigenvalues of A,
    // if any, have absolute values less than one, where an eigenvalue is
    // unobservable if Rank[lambda * I - A; C] < n.
    // Also, (A,C) is detectable if and only if (A',C') is stabilizable.
    int n = A.rows();
    Eigen::LDLT<Eigen::MatrixXd> ldlt(Q);
    Eigen::MatrixXd L = ldlt.matrixL();
    Eigen::MatrixXd D = ldlt.vectorD();
    Eigen::MatrixXd D_sqrt = Eigen::MatrixXd::Zero(n, n);
    for (int i = 0; i < n; i++) {
        D_sqrt(i, i) = sqrt(D(i));
    }
    Eigen::MatrixXd C = L * D_sqrt;
    check_stabilizable(A.transpose(), C.transpose());
}

// "Givens rotation" computes an orthogonal 2x2 matrix R such that
// it eliminates the 2nd coordinate of the vector [a,b]', i.e.,
// R * [ a ] = [ a_hat ]
//     [ b ]   [   0   ]
// The implementation is based on
// https://en.wikipedia.org/wiki/Givens_rotation#Stable_calculation
void Givens_rotation(double a, double b, Eigen::Ref<Eigen::Matrix2d> R, double eps = 1e-10) {
    double c, s;
    if (fabs(b) < eps) {
        c = (a < -eps ? -1 : 1);
        s = 0;
    } else if (fabs(a) < eps) {
        c = 0;
        s = -utils::sign(b);
    } else if (fabs(a) > fabs(b)) {
        double t = b / a;
        double u = utils::sign(a) * fabs(sqrt(1 + t * t));
        c = 1 / u;
        s = -c * t;
    } else {
        double t = a / b;
        double u = utils::sign(b) * fabs(sqrt(1 + t * t));
        s = -1 / u;
        c = -s * t;
    }
    R(0, 0) = c, R(0, 1) = -s, R(1, 0) = s, R(1, 1) = c;
}

// The arguments S, T, and Z will be changed.
void swap_block_11(Eigen::Ref<Eigen::MatrixXd> S, Eigen::Ref<Eigen::MatrixXd> T, Eigen::Ref<Eigen::MatrixXd> Z, int p) {
    int n2 = S.rows();
    Eigen::Matrix2d A = S.block<2, 2>(p, p);
    Eigen::Matrix2d B = T.block<2, 2>(p, p);
    Eigen::MatrixXd Z1 = Eigen::MatrixXd::Identity(n2, n2);
    Eigen::Matrix2d H = A(1, 1) * B - B(1, 1) * A;
    Givens_rotation(H(0, 1), H(0, 0), Z1.block<2, 2>(p, p));
    S = (S * Z1).eval();
    T = (T * Z1).eval();
    Z = (Z * Z1).eval();
    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(n2, n2);
    Givens_rotation(T(p, p), T(p + 1, p), Q.block<2, 2>(p, p));
    S = (Q * S).eval();
    T = (Q * T).eval();
    S(p + 1, p) = 0;
    T(p + 1, p) = 0;
}

// The arguments S, T, and Z will be changed.
void swap_block_21(Eigen::Ref<Eigen::MatrixXd> S, Eigen::Ref<Eigen::MatrixXd> T, Eigen::Ref<Eigen::MatrixXd> Z, int p) {
    int n2 = S.rows();
    Eigen::Matrix3d A = S.block<3, 3>(p, p);
    Eigen::Matrix3d B = T.block<3, 3>(p, p);
    // Compute H and eliminate H(1,0) by row operation.
    Eigen::Matrix3d H = A(2, 2) * B - B(2, 2) * A;
    Eigen::Matrix3d R = Eigen::MatrixXd::Identity(3, 3);
    Givens_rotation(H(0, 0), H(1, 0), R.block<2, 2>(0, 0));
    H = (R * H).eval();
    Eigen::MatrixXd Z1 = Eigen::MatrixXd::Identity(n2, n2);
    Eigen::MatrixXd Z2 = Eigen::MatrixXd::Identity(n2, n2);
    Eigen::MatrixXd Q1 = Eigen::MatrixXd::Identity(n2, n2);
    Eigen::MatrixXd Q2 = Eigen::MatrixXd::Identity(n2, n2);
    // Compute Z1, Z2, Q1, Q2.
    Givens_rotation(H(1, 2), H(1, 1), Z1.block<2, 2>(p + 1, p + 1));
    H = (H * Z1.block<3, 3>(p, p)).eval();
    Givens_rotation(H(0, 1), H(0, 0), Z2.block<2, 2>(p, p));
    S = (S * Z1).eval();
    T = (T * Z1).eval();
    Z = (Z * Z1 * Z2).eval();
    Givens_rotation(T(p + 1, p + 1), T(p + 2, p + 1), Q1.block<2, 2>(p + 1, p + 1));
    S = (Q1 * S * Z2).eval();
    T = (Q1 * T * Z2).eval();
    Givens_rotation(T(p, p), T(p + 1, p), Q2.block<2, 2>(p, p));
    S = (Q2 * S).eval();
    T = (Q2 * T).eval();
    S(p + 1, p) = 0;
    S(p + 2, p) = 0;
    T(p + 1, p) = 0;
    T(p + 2, p) = 0;
    T(p + 2, p + 1) = 0;
}

// The arguments S, T, and Z will be changed.
void swap_block_12(Eigen::Ref<Eigen::MatrixXd> S, Eigen::Ref<Eigen::MatrixXd> T, Eigen::Ref<Eigen::MatrixXd> Z, int p) {
    int n2 = S.rows();
    // Swap the role of S and T.
    Eigen::MatrixXd Z1 = Eigen::MatrixXd::Identity(n2, n2);
    Eigen::MatrixXd Z2 = Eigen::MatrixXd::Identity(n2, n2);
    Eigen::MatrixXd Q0 = Eigen::MatrixXd::Identity(n2, n2);
    Eigen::MatrixXd Q1 = Eigen::MatrixXd::Identity(n2, n2);
    Eigen::MatrixXd Q2 = Eigen::MatrixXd::Identity(n2, n2);
    Eigen::MatrixXd Q3 = Eigen::MatrixXd::Identity(n2, n2);
    Givens_rotation(S(p + 1, p + 1), S(p + 2, p + 1), Q0.block<2, 2>(p + 1, p + 1));
    S = (Q0 * S).eval();
    T = (Q0 * T).eval();
    Eigen::Matrix3d A = S.block<3, 3>(p, p);
    Eigen::Matrix3d B = T.block<3, 3>(p, p);
    // Compute H and eliminate H(2,1) by column operation.
    Eigen::Matrix3d H = B(0, 0) * A - A(0, 0) * B;
    Eigen::Matrix3d R = Eigen::MatrixXd::Identity(3, 3);
    Givens_rotation(H(2, 2), H(2, 1), R.block<2, 2>(1, 1));
    H = (H * R).eval();
    // Compute Q1, Q2, Z1, Z2.
    Givens_rotation(H(0, 1), H(1, 1), Q1.block<2, 2>(p, p));
    H = (Q1.block<3, 3>(p, p) * H).eval();
    Givens_rotation(H(1, 2), H(2, 2), Q2.block<2, 2>(p + 1, p + 1));
    S = (Q1 * S).eval();
    T = (Q1 * T).eval();
    Givens_rotation(S(p + 1, p + 1), S(p + 1, p), Z1.block<2, 2>(p, p));
    S = (Q2 * S * Z1).eval();
    T = (Q2 * T * Z1).eval();
    Givens_rotation(S(p + 2, p + 2), S(p + 2, p + 1), Z2.block<2, 2>(p + 1, p + 1));
    S = (S * Z2).eval();
    T = (T * Z2).eval();
    Z = (Z * Z1 * Z2).eval();
    // Swap back the role of S and T.
    Givens_rotation(T(p, p), T(p + 1, p), Q3.block<2, 2>(p, p));
    S = (Q3 * S).eval();
    T = (Q3 * T).eval();
    S(p + 2, p) = 0;
    S(p + 2, p + 1) = 0;
    T(p + 1, p) = 0;
    T(p + 2, p) = 0;
    T(p + 2, p + 1) = 0;
}

// The arguments S, T, and Z will be changed.
void swap_block_22(Eigen::Ref<Eigen::MatrixXd> S, Eigen::Ref<Eigen::MatrixXd> T, Eigen::Ref<Eigen::MatrixXd> Z, int p) {
    int n2 = S.rows();
    Eigen::MatrixXd A = S.block<4, 4>(p, p);
    Eigen::MatrixXd B = T.block<4, 4>(p, p);
    // Solve
    // A11 * X - Y A22 = A12
    // B11 * X - Y B22 = B12
    // Reduce to solve Cx=D, where x=[x1;...;x4;y1;...;y4].
    Eigen::Matrix<double, 8, 8> C = Eigen::Matrix<double, 8, 8>::Zero();
    Eigen::Matrix<double, 8, 1> D;
    // clang-format off
    C << A(0, 0), 0, A(0, 1), 0, -A(2, 2), -A(3, 2), 0, 0,
        0, A(0, 0), 0, A(0, 1), -A(2, 3), -A(3, 3), 0, 0,
        A(1, 0), 0, A(1, 1), 0, 0, 0, -A(2, 2), -A(3, 2),
        0, A(1, 0), 0, A(1, 1), 0, 0, -A(2, 3), -A(3, 3),
        B(0, 0), 0, B(0, 1), 0, -B(2, 2), -B(3, 2), 0, 0,
        0, B(0, 0), 0, B(0, 1), -B(2, 3), -B(3, 3), 0, 0,
        B(1, 0), 0, B(1, 1), 0, 0, 0, -B(2, 2), -B(3, 2),
        0, B(1, 0), 0, B(1, 1), 0, 0, -B(2, 3), -B(3, 3);
    // clang-format on
    D << A(0, 2), A(0, 3), A(1, 2), A(1, 3), B(0, 2), B(0, 3), B(1, 2), B(1, 3);
    Eigen::MatrixXd x = C.colPivHouseholderQr().solve(D);
    // Q * [ -Y ] = [ R_Y ] ,  Z' * [ -X ] = [ R_X ] .
    //     [ I  ]   [  0  ]         [ I  ] = [  0  ]
    Eigen::Matrix<double, 4, 2> X, Y;
    X << -x(0, 0), -x(1, 0), -x(2, 0), -x(3, 0), Eigen::Matrix2d::Identity();
    Y << -x(4, 0), -x(5, 0), -x(6, 0), -x(7, 0), Eigen::Matrix2d::Identity();
    Eigen::MatrixXd Q1 = Eigen::MatrixXd::Identity(n2, n2);
    Eigen::MatrixXd Z1 = Eigen::MatrixXd::Identity(n2, n2);
    Eigen::ColPivHouseholderQR<Eigen::Matrix<double, 4, 2>> qr1(X);
    Z1.block<4, 4>(p, p) = qr1.householderQ();
    Eigen::ColPivHouseholderQR<Eigen::Matrix<double, 4, 2>> qr2(Y);
    Q1.block<4, 4>(p, p) = qr2.householderQ().adjoint();
    // Apply transform Q1 * (S,T) * Z1.
    S = (Q1 * S * Z1).eval();
    T = (Q1 * T * Z1).eval();
    Z = (Z * Z1).eval();
    // Eliminate the T(p+3,p+2) entry.
    Eigen::MatrixXd Q2 = Eigen::MatrixXd::Identity(n2, n2);
    Givens_rotation(T(p + 2, p + 2), T(p + 3, p + 2), Q2.block<2, 2>(p + 2, p + 2));
    S = (Q2 * S).eval();
    T = (Q2 * T).eval();
    // Eliminate the T(p+1,p) entry.
    Eigen::MatrixXd Q3 = Eigen::MatrixXd::Identity(n2, n2);
    Givens_rotation(T(p, p), T(p + 1, p), Q3.block<2, 2>(p, p));
    S = (Q3 * S).eval();
    T = (Q3 * T).eval();
    S(p + 2, p) = 0;
    S(p + 2, p + 1) = 0;
    S(p + 3, p) = 0;
    S(p + 3, p + 1) = 0;
    T(p + 1, p) = 0;
    T(p + 2, p) = 0;
    T(p + 2, p + 1) = 0;
    T(p + 3, p) = 0;
    T(p + 3, p + 1) = 0;
    T(p + 3, p + 2) = 0;
}

void swap_block(Eigen::Ref<Eigen::MatrixXd> S, Eigen::Ref<Eigen::MatrixXd> T, Eigen::Ref<Eigen::MatrixXd> Z, int p,
                int q, int q_block_size, double eps = 1e-10) {
    int p_tmp = q, p_block_size;
    while (p_tmp-- > p) {
        p_block_size = 1;
        if (p_tmp >= 1 && fabs(S(p_tmp, p_tmp - 1)) > eps) {
            p_block_size = 2;
            p_tmp--;
        }
        switch (p_block_size * 10 + q_block_size) {
        case 11:
            swap_block_11(S, T, Z, p_tmp);
            break;
        case 21:
            swap_block_21(S, T, Z, p_tmp);
            break;
        case 12:
            swap_block_12(S, T, Z, p_tmp);
            break;
        case 22:
            swap_block_22(S, T, Z, p_tmp);
            break;
        }
    }
}

void reorder_eigen(Eigen::Ref<Eigen::MatrixXd> S, Eigen::Ref<Eigen::MatrixXd> T, Eigen::Ref<Eigen::MatrixXd> Z,
                   double eps = 1e-10) {
    // abs(a) < eps => a = 0
    int n2 = S.rows();
    int n = n2 / 2, p = 0, q = 0;

    // Find the first unstable p block.
    while (p < n) {
        if (fabs(S(p + 1, p)) < eps) {                                   // p block size = 1
            if (fabs(T(p, p)) > eps && fabs(S(p, p)) <= fabs(T(p, p))) { // stable
                p++;
                continue;
            }
        } else { // p block size = 2
            const double det_T = T(p, p) * T(p + 1, p + 1) - T(p + 1, p) * T(p, p + 1);
            if (fabs(det_T) > eps) {
                const double det_S = S(p, p) * S(p + 1, p + 1) - S(p + 1, p) * S(p, p + 1);
                if (fabs(det_S) <= fabs(det_T)) { // stable
                    p += 2;
                    continue;
                }
            }
        }
        break;
    }
    q = p;

    // Make the first n generalized eigenvalues stable.
    while (p < n && q < n2) {
        // Update q.
        int q_block_size = 0;
        while (q < n2) {
            if (q == n2 - 1 || fabs(S(q + 1, q)) < eps) { // block size = 1
                if (fabs(T(q, q)) > eps && fabs(S(q, q)) <= fabs(T(q, q))) {
                    q_block_size = 1;
                    break;
                }
                q++;
            } else { // block size = 2
                const double det_T = T(q, q) * T(q + 1, q + 1) - T(q + 1, q) * T(q, q + 1);
                if (fabs(det_T) > eps) {
                    const double det_S = S(q, q) * S(q + 1, q + 1) - S(q + 1, q) * S(q, q + 1);
                    if (fabs(det_S) <= fabs(det_T)) {
                        q_block_size = 2;
                        break;
                    }
                }
                q += 2;
            }
        }
        if (q >= n2)
            VERNON_PANIC("fail to find enough stable eigenvalues");
        // Swap blocks pointed by p and q.
        if (p != q) {
            swap_block(S, T, Z, p, q, q_block_size);
            p += q_block_size;
            q += q_block_size;
        }
    }
    if (p < n && q >= n2)
        VERNON_PANIC("fail to find enough stable eigenvalues");
}

Eigen::MatrixXd discreteAlgebraicRiccatiEquation(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                                 const Eigen::Ref<const Eigen::MatrixXd> &B,
                                                 const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                 const Eigen::Ref<const Eigen::MatrixXd> &R) {
    Eigen::Index n = B.rows();
    Eigen::Index m = B.cols();
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(Q);
    Eigen::LLT<Eigen::MatrixXd> R_cholesky(R);
    check_stabilizable(A, B);
    check_detectable(A, Q);

    Eigen::MatrixXd M(2 * n, 2 * n);
    Eigen::MatrixXd L(2 * n, 2 * n);
    M << A, Eigen::MatrixXd::Zero(n, n), -Q, Eigen::MatrixXd::Identity(n, n);
    L << Eigen::MatrixXd::Identity(n, n), B * R.inverse() * B.transpose(), Eigen::MatrixXd::Zero(n, n), A.transpose();

    // QZ decomposition of M and L
    // QMZ = S, QLZ = T
    // where Q and Z are real orthogonal matrixes
    // T is upper-triangular matrix, and S is upper quasi-triangular matrix
    Eigen::RealQZ<Eigen::MatrixXd> qz(2 * n);
    qz.compute(M, L);
    // M = Q S Z,  L = Q T Z (Q and Z computed by Eigen package
    // are adjoints of Q and Z above)
    Eigen::MatrixXd matrix_S = qz.matrixS();
    Eigen::MatrixXd matrix_T = qz.matrixT();
    Eigen::MatrixXd matrix_Z = qz.matrixZ().adjoint();

    // Reorder the generalized eigenvalues of (S,T).
    Eigen::MatrixXd Z2 = Eigen::MatrixXd::Identity(2 * n, 2 * n);
    reorder_eigen(matrix_S, matrix_T, Z2);
    matrix_Z = (matrix_Z * Z2).eval();

    // The first n columns of Z is ( U1 ) .
    //                             ( U2 )
    //            -1
    // X = U2 * U1   is a solution of the discrete time Riccati equation.
    Eigen::MatrixXd U1 = matrix_Z.block(0, 0, n, n);
    Eigen::MatrixXd U2 = matrix_Z.block(n, 0, n, n);
    Eigen::MatrixXd X = U2 * U1.inverse();
    X = (X + X.adjoint().eval()) / 2.0;
    return X;
}

Eigen::MatrixXd discreteAlgebraicRiccatiEquation(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                                 const Eigen::Ref<const Eigen::MatrixXd> &B,
                                                 const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                 const Eigen::Ref<const Eigen::MatrixXd> &R,
                                                 const Eigen::Ref<const Eigen::MatrixXd> &N) {
    Eigen::MatrixXd A2 = A - B * R.llt().solve(N.transpose());
    Eigen::MatrixXd Q2 = Q - N * R.llt().solve(N.transpose());
    return discreteAlgebraicRiccatiEquation(A2, B, Q2, R);
}

Eigen::MatrixXd continuousAlgebraicRiccatiEquation(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                                   const Eigen::Ref<const Eigen::MatrixXd> &B,
                                                   const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                   const Eigen::Ref<const Eigen::MatrixXd> &R) {

    Eigen::LLT<Eigen::MatrixXd> R_cholesky(R);
    VERNON_EXPECT(R_cholesky.info() == Eigen::Success, "R must be positive definite");
    return continuousAlgebraicRiccatiEquation(A, B, Q, R_cholesky);
}

/// This is functionally the same as
/// ContinuousAlgebraicRiccatiEquation(A, B, Q, R).
/// The Cholesky decomposition of R is passed in instead of R.
Eigen::MatrixXd continuousAlgebraicRiccatiEquation(const Eigen::Ref<const Eigen::MatrixXd> &A,
                                                   const Eigen::Ref<const Eigen::MatrixXd> &B,
                                                   const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                   const Eigen::LLT<Eigen::MatrixXd> &R_cholesky) {
    const Eigen::Index n = B.rows();
    const Eigen::Index m = B.cols();

    Eigen::MatrixXd H(2 * n, 2 * n);

    H << A, B * R_cholesky.solve(B.transpose()), Q, -A.transpose();
    // For the closed-loop system ẋ = (A+BK)x (where K is the LQR controller
    // gain), we denote the eigenvalues of A+BK as λ₁, ..., λₙ, then with Q
    // satisfying the algebraic Riccati equation, the eigenvalues of H are λ₁,
    // ..., λₙ and -λ₁, ..., -λₙ (refer to
    // https://stanford.edu/class/ee363/lectures/clqr.pdf for more details). Since
    // the LQR gains should stabilize the closed-loop system, we know that the
    // real parts of λ₁, ..., λₙ should be strictly negative. Hence half of the
    // eigenvalues of H should have strictly negative real parts, and the other
    // half have strictly positive real parts.
    if (H.determinant() == 0) {
        // If H.determinant() is 0, then H must have at least one eigenvalue being
        // 0, contradicting to the requirement on H. This is a sufficient condition
        // for the system being stabilizable and detectable, and checking the
        // determinant is cheap.
        VERNON_PANIC("ContinuousAlgebraicRiccatiEquation fails. The Hamiltonian is not "
                     "invertible. Either your (A, B) is not stabilizable, or (Q, A) is not "
                     "detectable.");
    }
    // Now we actually check if the system is stabilizable and detectable.
    constexpr bool continuous_time = true;
    constexpr std::optional<double> threshold = std::nullopt;

    Eigen::MatrixXd Z = H;
    Eigen::MatrixXd Z_old;

    // these could be options
    const double tolerance = 1e-9;
    const int max_iterations = 100;

    double relative_norm;
    size_t iteration = 0;

    const double p = static_cast<double>(Z.rows());

    do {
        Z_old = Z;
        // R. Byers. Solving the algebraic Riccati equation with the matrix sign
        // function. Linear Algebra Appl., 85:267–279, 1987
        // Added determinant scaling to improve convergence (converges in rough half
        // the iterations with this)
        double ck = std::pow(std::abs(Z.determinant()), -1.0 / p);
        Z *= ck;
        Z = Z - 0.5 * (Z - Z.inverse());
        relative_norm = (Z - Z_old).norm();
        iteration++;
    } while (iteration < max_iterations && relative_norm > tolerance);

    Eigen::MatrixXd W11 = Z.block(0, 0, n, n);
    Eigen::MatrixXd W12 = Z.block(0, n, n, n);
    Eigen::MatrixXd W21 = Z.block(n, 0, n, n);
    Eigen::MatrixXd W22 = Z.block(n, n, n, n);

    Eigen::MatrixXd lhs(2 * n, n);
    Eigen::MatrixXd rhs(2 * n, n);
    Eigen::MatrixXd eye = Eigen::MatrixXd::Identity(n, n);
    lhs << W12, W22 + eye;
    rhs << W11 + eye, W21;

    Eigen::JacobiSVD<Eigen::MatrixXd> svd(lhs, Eigen::ComputeThinU | Eigen::ComputeThinV);

    return svd.solve(rhs);
}

} // namespace robotics
} // namespace vernon
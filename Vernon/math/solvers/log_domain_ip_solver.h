#ifndef VERNON_LOG_DOMAIN_IP_SOLVER_H
#define VERNON_LOG_DOMAIN_IP_SOLVER_H

#include "math/integrator/numeric_integrator.hpp"

namespace vernon {

class AutoDiff {
public:
    static double jacobian(std::function<AutoDiffXd(const AutoDiffXd &)> f, double param) {
        AutoDiffXd auto_diff_scalar;
        auto_diff_scalar.value() = param;
        auto_diff_scalar.derivatives() = Eigen::VectorXd::Ones(1);

        AutoDiffXd result = f(auto_diff_scalar);
        // R -> R, Jacobian's dimension should be R
        return result.derivatives()(0);
    }
    static Eigen::VectorXd jacobian(std::function<AutoDiffVecXd(const AutoDiffXd &)> f, double param) {
        AutoDiffXd auto_diff_scalar;
        auto_diff_scalar.value() = param;
        auto_diff_scalar.derivatives() = Eigen::VectorXd::Ones(1);

        AutoDiffVecXd result = f(auto_diff_scalar);
        // R -> R^m, Jacobian's dimension should be R^m
        int m = result.size();
        Eigen::VectorXd jacobi(m);
        for (int i = 0; i < m; ++i) {
            jacobi(i) = result(i).derivatives()(0);
        }
        return jacobi;
    }
    static Eigen::MatrixXd jacobian(std::function<AutoDiffVecXd(const AutoDiffVecXd &)> f,
                                    const Eigen::VectorXd &param) {
        int size = param.size();
        AutoDiffVecXd stacked_vec(size);
        for (int i = 0; i < size; ++i) {
            stacked_vec(i).value() = param(i);
            stacked_vec(i).derivatives() = Eigen::VectorXd::Zero(size);
            stacked_vec(i).derivatives()(i) = 1;
        }
        AutoDiffVecXd result = f(stacked_vec);
        // R^n -> R^m, Jacobian's dimension should be R^{mxn}
        Eigen::MatrixXd jacobi(result.size(), size);
        for (int i = 0; i < result.size(); ++i) {
            jacobi.row(i) = result(i).derivatives().transpose();
        }
        return jacobi;
    }
    static Eigen::RowVectorXd jacobian(std::function<AutoDiffXd(const AutoDiffVecXd &)> f,
                                       const Eigen::VectorXd &param) {
        int size = param.size();
        AutoDiffVecXd stacked_vec(size);
        for (int i = 0; i < size; ++i) {
            stacked_vec(i).value() = param(i);
            stacked_vec(i).derivatives() = Eigen::VectorXd::Zero(size);
            stacked_vec(i).derivatives()(i) = 1;
        }
        AutoDiffXd result = f(stacked_vec);
        // R^n -> R, Jacobian's dimension should be R^{1xn}
        return result.derivatives().transpose();
    }
};

// min_x f(x) = x^T*Q*x + q^T*x
// s.t.  Ax - b = 0
//       Gx - h >= 0
// L(x,\mu,\lambda) = f(x) + \mu*(Ax-b)-\lambda*(Gx-h)
// A. KKT Conditions
// df/dx+A^T*\mu-G^T*\lambda = 0    stationary
// Ax - b = 0                   primal feasibility
// Gx - h >= 0
// \lambda >= 0                 dual feasibility
// \lambda*(Gx-h)=0               complementarity

// B. Relax Complementarity
// Gx - h = s
// s >= 0
// \lambda s = 1^T \rou

// C. Log-domain Substitution
// \lambda = sqrt(\rou)*e^{-\delta}
// s = sqrt(\rou)*e^{\delta}
// final conditions:
// df/dx+A^T*\mu-G^T*sqrt(\rou)*e^{-\delta} = 0
// Ax - b = 0
// Gx - h = sqrt(\rou)*e^{\delta}

class LogDomainInteriorPointSolver {
public:
    LogDomainInteriorPointSolver() = default;
    /// \brief cost = x^T*Q*x+q^T*x
    void addQuadraticCost(const Eigen::MatrixXd &Q, const Eigen::VectorXd &q);

    /// \brief constraint with c(x) = 0
    void addEqualityConstraint(std::function<double(const Eigen::VectorXd &)> eval,
                               std::function<Eigen::VectorXd(const Eigen::VectorXd &)> grad);

    /// \brief constraint with c(x) = 0
    void addEqualityConstraint(std::function<Eigen::VectorXd(const Eigen::VectorXd &)> eval,
                               std::function<Eigen::MatrixXd(const Eigen::VectorXd &)> grad);

    /// \brief constraint with d(x) >= 0
    void addInequalityConstraint(std::function<double(const Eigen::VectorXd &)> eval,
                                 std::function<Eigen::VectorXd(const Eigen::VectorXd &)> grad);

    /// \brief constraint with d(x) >= 0
    void addInequalityConstraint(std::function<Eigen::VectorXd(const Eigen::VectorXd &)> eval,
                                 std::function<Eigen::MatrixXd(const Eigen::VectorXd &)> grad);

    Eigen::VectorXd getSolution(double tol = 1e-8, int max_iters = 100);

private:
    /// \brief origin problem kkt
    Eigen::VectorXd KKTConditions(const Eigen::VectorXd &z, double rho);
    /// \brief relax problem kkt
    Eigen::VectorXd ipKKTConditions(const Eigen::VectorXd &z, double rho);

    Eigen::MatrixXd ipKKTJacobian(const Eigen::VectorXd &z, double rho);

    int solution_length{0};
    std::function<Eigen::VectorXd(const Eigen::VectorXd &)> cost_gradient;
    std::function<Eigen::MatrixXd(const Eigen::VectorXd &)> cost_hessian;
    // equlity constraint
    int equality_num{0};
    std::function<Eigen::VectorXd(const Eigen::VectorXd &)> equality_eval;
    std::function<Eigen::MatrixXd(const Eigen::VectorXd &)> equality_gradient;
    // inequlity constraint
    int inequality_num{0};
    std::function<Eigen::VectorXd(const Eigen::VectorXd &)> inequality_eval;
    std::function<Eigen::MatrixXd(const Eigen::VectorXd &)> inequality_gradient;
};

} // namespace vernon

#endif
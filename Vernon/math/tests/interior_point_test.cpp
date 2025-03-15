#include "macro.h"
#include "math/integrator/numeric_integrator.hpp"
#include "math/symbolic/symbolic.h"
#include <gtest/gtest.h>
#include <random>
using namespace vernon;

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

struct ProblemParam {
    // f(x) = x^T*Q*x + q^T*x
    Eigen::MatrixXd Q;
    Eigen::VectorXd q;
    // Ax - b = 0
    Eigen::MatrixXd A;
    Eigen::VectorXd b;
    // Gx - h >= 0
    Eigen::MatrixXd G;
    Eigen::VectorXd h;

    Eigen::VectorXd xi;
    Eigen::VectorXd mu;
    Eigen::VectorXd delta;
};

class QPSolver {
public:
    /// \brief cost = x^T*Q*x+q^T*x
    QPSolver(Eigen::MatrixXd Q, Eigen::VectorXd q) : _Q(std::move(Q)), _q(std::move(q)) {}
    void addEqualityConstraint(Eigen::MatrixXd A, Eigen::VectorXd b) {
        // _A = std::move(A);
        // _b = std::move(b);
    }
    void addInequalityConstraint(Eigen::MatrixXd G, Eigen::VectorXd h) {
        // _G = std::move(G);
        // _h = std::move(h);
    }
    Eigen::VectorXd getSolution(const ProblemParam &param, double tol = 1e-8, int max_iters = 100) {
        int n = param.q.size();
        int m = param.b.size();
        int p = param.h.size();
        double rho = 1.0;
        Eigen::VectorXd z = Eigen::VectorXd::Zero(n + m + p);
        for (int i = 0; i < max_iters; ++i) {
            Eigen::VectorXd val = ipKKTConditions(param, z, rho);
            Eigen::MatrixXd jacobi = ipKKTJacobian(param, z, rho);
            // find f(x) = 0
            // f(x + delta_x) = f(x) + grad(x) * delta_x = 0
            // delta_x = -grad(x)*f(x)
            Eigen::VectorXd delta_z = jacobi.fullPivHouseholderQr().solve(-val);
            // linesearch and update x
            double alpha = 1.0;
            // for (int i = 0; i < max_iters; ++i) {
            //     if (ipKKTConditions(z + alpha * delta_z) < ipKKTConditions(z))
            //         break;
            //     alpha *= 0.5;
            // }
            z = z + alpha * delta_z;
            if (KKTConditions(param, z, rho).norm() < tol) {
                break;
            } else if (ipKKTConditions(param, z, rho).norm() < tol) {
                rho *= 0.1;
            }
        }
        return z;
    }

private:
    Eigen::VectorXd gradf(const ProblemParam &param, const Eigen::VectorXd &x) { return param.Q * x + param.q; }
    Eigen::VectorXd KKTConditions(const ProblemParam &param, const Eigen::VectorXd &z, double rho) {
        const Eigen::VectorXd &x = param.xi;
        const Eigen::VectorXd &mu = param.mu;
        const Eigen::VectorXd &delta = param.delta;
        int n = x.size();
        int m = param.A.rows();
        int p = mu.size();
        Eigen::VectorXd lambda(p);
        Eigen::VectorXd conditions(n + m + 3 * p);
        for (int i = 0; i < p; ++i) {
            lambda(i) = std::sqrt(rho) * std::exp(-delta(i));
        }
        // stationary condition
        conditions.segment(0, n) = gradf(param, x) + param.A.transpose() * mu - param.G.transpose() * lambda;
        // primal feasibility
        conditions.segment(n, m) = param.A * x - param.b;

        Eigen::VectorXd inequal = param.G * x - param.h;
        conditions.segment(n + m, p) = inequal;
        for (int i = 0; i < p; ++i) {
            conditions(n + m + i) = std::max(0.0, conditions(n + m + i));
        }
        // dual feasibility
        conditions.segment(n + m + p, p) = lambda;
        for (int i = 0; i < p; ++i) {
            conditions(n + m + p + i) = std::max(0.0, conditions(n + m + p + i));
        }
        // complementarity
        for (int i = 0; i < p; ++i) {
            conditions(n + m + 2 * p + i) = lambda(i) * inequal(i);
        }
        return conditions;
    }
    Eigen::VectorXd ipKKTConditions(const ProblemParam &param, const Eigen::VectorXd &z, double rho) {
        const Eigen::VectorXd &x = param.xi;
        const Eigen::VectorXd &mu = param.mu;
        const Eigen::VectorXd &delta = param.delta;
        int n = x.size();
        int m = mu.size();
        int p = delta.size();
        Eigen::VectorXd lambda(p);
        Eigen::VectorXd s(p);
        Eigen::VectorXd conditions(n + m + p);
        for (int i = 0; i < p; ++i) {
            lambda(i) = std::sqrt(rho) * std::exp(-delta(i));
            s(i) = std::sqrt(rho) * std::exp(delta(i));
        }
        conditions.segment(0, n) = gradf(param, x) + param.A.transpose() * mu - param.G.transpose() * lambda;
        conditions.segment(n, m) = param.A * x - param.b;
        conditions.segment(n + m, p) = param.G * x - param.h - s;
        return conditions;
    }

    Eigen::MatrixXd ipKKTJacobian(const ProblemParam &param, const Eigen::VectorXd &z, double rho) {
        // full newton
        const Eigen::VectorXd &x = param.xi;
        const Eigen::VectorXd &mu = param.mu;
        const Eigen::VectorXd &delta = param.delta;
        int n = x.size();
        int m = mu.size();
        int p = delta.size();
        Eigen::MatrixXd jacobian(n + m + p, n + m + p);
        jacobian.setZero();
        Eigen::VectorXd lambda(p);
        Eigen::VectorXd s(p);
        for (int i = 0; i < p; ++i) {
            lambda(i) = std::sqrt(rho) * std::exp(-delta(i));
            s(i) = std::sqrt(rho) * std::exp(delta(i));
        }
        Eigen::MatrixXd ddelta = Eigen::MatrixXd::Identity(p, p);
        for (int i = 0; i < p; ++i) {
            ddelta(i, i) = lambda(i);
        }
        // df/dx
        jacobian.block(0, 0, n, n) = param.Q;
        // df/dmu
        jacobian.block(0, n, n, m) = param.A.transpose();
        // df/ddelta
        jacobian.block(0, n + m, n, p) = param.G.transpose() * ddelta;
        // d1/dx
        jacobian.block(n, 0, m, n) = param.A;
        // d2/dx
        jacobian.block(n + m, 0, p, n) = param.G;
        // d2/ddelta
        for (int i = 0; i < p; ++i) {
            ddelta(i, i) = s(i);
        }
        jacobian.block(n + m, n + m, p, p) = ddelta;
        return jacobian;
    }
    Eigen::MatrixXd _Q;
    Eigen::VectorXd _q;
    // equlity constraint
    // Option<Eigen::MatrixXd> _A;
    // Option<Eigen::VectorXd> _b;
    // // inequlity constraint
    // Option<Eigen::MatrixXd> _G;
    // Option<Eigen::VectorXd> _h;
};

TEST(InteriorPointMethodTest, Solver) {}
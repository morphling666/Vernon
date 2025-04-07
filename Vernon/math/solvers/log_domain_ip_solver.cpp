#include "log_domain_ip_solver.h"
#include "utils/format.hpp"

namespace vernon {

void LogDomainInteriorPointSolver::addQuadraticCost(const Eigen::MatrixXd &Q, const Eigen::VectorXd &q) {
    int rows = Q.rows();
    VERNON_EXPECT(Q.cols() == rows && q.size() == rows, "Quadratic cost Q,q dimension not match");
    cost_gradient = [Q, q](const Eigen::VectorXd &x) { return Q * x + q; };
    cost_hessian = [Q](const Eigen::VectorXd &x) { return Q; };
    solution_length = rows;
}
/// \brief constraint with c(x) = 0
void LogDomainInteriorPointSolver::addEqualityConstraint(std::function<double(const Eigen::VectorXd &)> eval,
                                                         std::function<Eigen::VectorXd(const Eigen::VectorXd &)> grad) {
    addEqualityConstraint(
        [eval = std::move(eval)](const Eigen::VectorXd &x) {
            Eigen::VectorXd result(1);
            result(0) = eval(x);
            return result;
        },
        [grad = std::move(grad)](const Eigen::VectorXd &x) {
            int rows = x.size();
            Eigen::MatrixXd result(rows, 1);
            result.block(0, 0, rows, 1) = grad(x);
            return result;
        });
}
/// \brief constraint with c(x) = 0
void LogDomainInteriorPointSolver::addEqualityConstraint(std::function<Eigen::VectorXd(const Eigen::VectorXd &)> eval,
                                                         std::function<Eigen::MatrixXd(const Eigen::VectorXd &)> grad) {
    if (equality_eval) {
        auto eval_copy = equality_eval;
        equality_eval = [eval_copy = std::move(eval_copy), eval = std::move(eval)](const Eigen::VectorXd &x) {
            Eigen::VectorXd old_result = eval_copy(x);
            Eigen::VectorXd new_result = eval(x);
            int old_rows = old_result.size();
            int new_rows = new_result.size();
            Eigen::VectorXd result(old_rows + new_rows);
            result.segment(0, old_rows) = old_result;
            result.segment(old_rows, new_rows) = new_result;
            return result;
        };
    } else {
        equality_eval = std::move(eval);
    }
    if (equality_gradient) {
        auto grad_copy = equality_gradient;
        equality_gradient = [grad_copy = std::move(grad_copy), grad = std::move(grad)](const Eigen::VectorXd &x) {
            Eigen::MatrixXd old_result = grad_copy(x);
            Eigen::MatrixXd new_result = grad(x);
            int rows = old_result.rows();
            VERNON_EXPECT(new_result.rows() == rows && x.size() == rows, "Equality gradient rows number not match");
            int old_cols = old_result.cols();
            int new_cols = new_result.cols();
            Eigen::MatrixXd result(rows, old_cols + new_cols);
            result.block(0, 0, rows, old_cols) = old_result;
            result.block(0, old_cols, rows, new_cols) = new_result;
            return result;
        };
    } else {
        equality_gradient = std::move(grad);
    }
}
/// \brief constraint with d(x) >= 0
void LogDomainInteriorPointSolver::addInequalityConstraint(
    std::function<double(const Eigen::VectorXd &)> eval, std::function<Eigen::VectorXd(const Eigen::VectorXd &)> grad) {
    addInequalityConstraint(
        [eval = std::move(eval)](const Eigen::VectorXd &x) {
            Eigen::VectorXd result(1);
            result(0) = eval(x);
            return result;
        },
        [grad = std::move(grad)](const Eigen::VectorXd &x) {
            int rows = x.size();
            Eigen::MatrixXd result(rows, 1);
            result.block(0, 0, rows, 1) = grad(x);
            return result;
        });
}
/// \brief constraint with d(x) >= 0
void LogDomainInteriorPointSolver::addInequalityConstraint(
    std::function<Eigen::VectorXd(const Eigen::VectorXd &)> eval,
    std::function<Eigen::MatrixXd(const Eigen::VectorXd &)> grad) {
    if (inequality_eval) {
        auto eval_copy = inequality_eval;
        inequality_eval = [eval_copy = std::move(eval_copy), eval = std::move(eval)](const Eigen::VectorXd &x) {
            Eigen::VectorXd old_result = eval_copy(x);
            Eigen::VectorXd new_result = eval(x);
            int old_rows = old_result.size();
            int new_rows = new_result.size();
            Eigen::VectorXd result(old_rows + new_rows);
            result.segment(0, old_rows) = old_result;
            result.segment(old_rows, new_rows) = new_result;
            return result;
        };
    } else {
        inequality_eval = std::move(eval);
    }
    if (inequality_gradient) {
        auto grad_copy = inequality_gradient;
        inequality_gradient = [grad_copy = std::move(grad_copy), grad = std::move(grad)](const Eigen::VectorXd &x) {
            Eigen::MatrixXd old_result = grad_copy(x);
            Eigen::MatrixXd new_result = grad(x);
            int rows = old_result.rows();
            VERNON_EXPECT(new_result.rows() == rows && x.size() == rows, "Equality gradient rows number not match");
            int old_cols = old_result.cols();
            int new_cols = new_result.cols();
            Eigen::MatrixXd result(rows, old_cols + new_cols);
            result.block(0, 0, rows, old_cols) = old_result;
            result.block(0, old_cols, rows, new_cols) = new_result;
            return result;
        };
    } else {
        inequality_gradient = std::move(grad);
    }
}
Eigen::VectorXd LogDomainInteriorPointSolver::getSolution(double tol, int max_iters) {
    if (!solution_length) {
        // no cost, return empty vector
        return Eigen::VectorXd{};
    }
    Eigen::VectorXd result = Eigen::VectorXd::Zero(solution_length);
    equality_num = 0;
    if (equality_eval) {
        equality_num = equality_eval(result).size();
    }
    inequality_num = 0;
    if (inequality_eval) {
        inequality_num = inequality_eval(result).size();
    }
    int total_var_num = solution_length + equality_num + inequality_num;
    Eigen::VectorXd z = Eigen::VectorXd::Zero(total_var_num);
    if (!inequality_num) {
        // call normal newtons method
        return newtonsMethod([this](const Eigen::VectorXd &z) { return ipKKTConditions(z, 1.0); },
                             [this](const Eigen::VectorXd &z) { return ipKKTJacobian(z, 1.0); },
                             [this](const Eigen::VectorXd &z) { return ipKKTConditions(z, 1.0).norm(); }, z, tol,
                             max_iters);
    }
    // has inequality
    double rho = 0.1;
    for (int i = 0; i < max_iters; ++i) {
        Eigen::VectorXd val = ipKKTConditions(z, rho);
        Eigen::MatrixXd jacobi = ipKKTJacobian(z, rho);
        // find f(x) = 0
        // f(x + delta_x) = f(x) + grad(x) * delta_x = 0
        // delta_x = -grad(x)^{-1}*f(x)
        Eigen::VectorXd delta_z = jacobi.fullPivHouseholderQr().solve(-val);
        // linesearch and update x
        double alpha = 1.0;
        for (int i = 0; i < max_iters; ++i) {
            if (ipKKTConditions(z + alpha * delta_z, rho).norm() < ipKKTConditions(z, rho).norm())
                break;
            alpha *= 0.5;
        }
        z = z + alpha * delta_z;
        if (KKTConditions(z, rho).norm() < tol) {
            break;
        } else if (ipKKTConditions(z, rho).norm() < tol) {
            rho *= 0.1;
        }
    }
    return z;
}

Eigen::VectorXd LogDomainInteriorPointSolver::KKTConditions(const Eigen::VectorXd &z, double rho) {
    int n = solution_length;
    int m = equality_num;
    int p = inequality_num;
    int total_var_num = n + m + 3 * p;
    Eigen::VectorXd x = z.segment(0, n);
    Eigen::VectorXd conditions(total_var_num);
    conditions.segment(0, n) = cost_gradient(x);
    if (m) {
        Eigen::VectorXd mu = z.segment(n, m);
        // stationary condition
        conditions.segment(0, n) += equality_gradient(x) * mu;
        // primal feasibility
        conditions.segment(n, m) = equality_eval(x);
    }
    if (p) {
        Eigen::VectorXd delta = z.segment(n + m, p);
        Eigen::VectorXd lambda(p);
        for (int i = 0; i < p; ++i) {
            lambda(i) = std::sqrt(rho) * std::exp(-delta(i));
        }
        // stationary condition
        conditions.segment(0, n) -= inequality_gradient(x) * lambda;
        // primal feasibility
        Eigen::VectorXd inequal = inequality_eval(x);
        conditions.segment(n + m, p) = inequal;
        // cut value with less than 0
        // for (int i = 0; i < p; ++i) {
        //     conditions(n + m + i) = std::max(0.0, inequal(i));
        // }
        // dual feasibility
        conditions.segment(n + m + p, p) = lambda;
        // cut value with less than 0
        // for (int i = 0; i < p; ++i) {
        //     conditions(n + m + p + i) = std::max(0.0, lambda(i));
        // }
        // complementarity
        for (int i = 0; i < p; ++i) {
            conditions(n + m + 2 * p + i) = lambda(i) * inequal(i);
        }
    }
    return conditions;
}
Eigen::VectorXd LogDomainInteriorPointSolver::ipKKTConditions(const Eigen::VectorXd &z, double rho) {
    int n = solution_length;
    int m = equality_num;
    int p = inequality_num;
    int total_var_num = n + m + p;
    Eigen::VectorXd x = z.segment(0, n);
    Eigen::VectorXd conditions(total_var_num);
    conditions.segment(0, n) = cost_gradient(x);
    if (m) {
        // has equality constraint
        Eigen::VectorXd mu = z.segment(n, m);
        conditions.segment(0, n) += equality_gradient(x) * mu;
        conditions.segment(n, m) = equality_eval(x);
    }
    if (p) {
        // has equality constraint
        Eigen::VectorXd delta = z.segment(n + m, p);
        Eigen::VectorXd lambda(p);
        Eigen::VectorXd s(p);
        for (int i = 0; i < p; ++i) {
            lambda(i) = std::sqrt(rho) * std::exp(-delta(i));
            s(i) = std::sqrt(rho) * std::exp(delta(i));
        }
        conditions.segment(0, n) -= inequality_gradient(x) * lambda;
        conditions.segment(n + m, p) = inequality_eval(x) - s;
    }
    return conditions;
}

Eigen::MatrixXd LogDomainInteriorPointSolver::ipKKTJacobian(const Eigen::VectorXd &z, double rho) {
    // guass newton
    int n = solution_length;
    int m = equality_num;
    int p = inequality_num;
    int total_var_num = n + m + p;
    Eigen::VectorXd x = z.segment(0, n);
    Eigen::MatrixXd jacobian = Eigen::MatrixXd::Zero(total_var_num, total_var_num);
    Eigen::MatrixXd regularizer = 1e-3 * Eigen::MatrixXd::Identity(total_var_num, total_var_num);
    jacobian.block(0, 0, n, n) = cost_hessian(x);
    if (m) {
        // has equality constraints
        Eigen::VectorXd mu = z.segment(n, m);
        // dL/dmu
        Eigen::MatrixXd c_grad = equality_gradient(x);
        jacobian.block(0, n, n, m) = c_grad;
        // dc/dx
        jacobian.block(n, 0, m, n) = c_grad.transpose();
    }
    if (p) {
        Eigen::VectorXd delta = z.segment(n + m, p);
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
        // dL/ddelta
        Eigen::MatrixXd d_grad = inequality_gradient(x);
        jacobian.block(0, n + m, n, p) = d_grad * ddelta;
        // dd/dx
        jacobian.block(n + m, 0, p, n) = d_grad.transpose();
        // dd/ddelta
        for (int i = 0; i < p; ++i) {
            ddelta(i, i) = s(i);
        }
        jacobian.block(n + m, n + m, p, p) = -ddelta;
    }
    return jacobian + regularizer;
}
} // namespace vernon
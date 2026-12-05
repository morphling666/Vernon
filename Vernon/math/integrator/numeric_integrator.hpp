#ifndef VERNON_NUMERIC_INTEGRATOR_HPP
#define VERNON_NUMERIC_INTEGRATOR_HPP

#include <functional>
#include <utility>

#include <Eigen/Dense>

#include "math/autodiff.h"

namespace vernon {

inline double lineSearch(const Eigen::VectorXd &z, const Eigen::VectorXd &delta_z,
                         std::function<double(const Eigen::VectorXd &)> merit_fx, int max_iters = 10) {
    double alpha = 1.0;
    for (int i = 0; i < max_iters; ++i) {
        if (merit_fx(z + alpha * delta_z) < merit_fx(z))
            break;
        alpha *= 0.5;
    }
    return alpha;
}

using ValueAndJacobian = std::pair<Eigen::VectorXd, Eigen::MatrixXd>;

inline Eigen::VectorXd newtonsMethod(std::function<Eigen::VectorXd(const Eigen::VectorXd &)> eval,
                                     std::function<Eigen::MatrixXd(const Eigen::VectorXd &)> eval_jacobi,
                                     std::function<double(const Eigen::VectorXd &)> merit_fx,
                                     Eigen::VectorXd initial_guess, double tol = 1e-10, int max_iters = 50) {
    // initialize guess
    Eigen::VectorXd z = initial_guess;
    for (int i = 0; i < max_iters; ++i) {
        Eigen::VectorXd val = eval(z);
        if (val.norm() < tol)
            break;
        // find f(x) = 0
        // f(x + delta_x) = f(x) + grad(x) * delta_x = 0
        // delta_x = -grad(x)*f(x)
        Eigen::VectorXd delta_z = eval_jacobi(z).fullPivHouseholderQr().solve(-val);
        // linesearch and update x
        double alpha = lineSearch(z, delta_z, merit_fx);
        z = z + alpha * delta_z;
    }
    return z;
}

inline Eigen::VectorXd newtonsMethod(std::function<ValueAndJacobian(const Eigen::VectorXd &)> auto_diff_func,
                                     Eigen::VectorXd initial_guess, double tol = 1e-13, int max_iters = 10) {

    // initialize guess
    Eigen::VectorXd x = initial_guess;
    for (int i = 0; i < max_iters; ++i) {
        ValueAndJacobian val_jacobi = auto_diff_func(x);
        const Eigen::VectorXd &val = val_jacobi.first;
        if (val.norm() < tol)
            break;
        // find f(x) = 0
        // f(x + delta_x) = f(x) + grad(x) * delta_x = 0
        // delta_x = -grad(x)*f(x)
        Eigen::VectorXd delta_x = val_jacobi.second.fullPivHouseholderQr().solve(-val);
        x = x + delta_x;
    }
    return x;
}

class NumericIntegrator {
    /// x as autodiff variables, each the derivative of itself.
    static AutoDiffVecXd seedAutoDiff(const Eigen::VectorXd &x) {
        AutoDiffVecXd seeded(x.size());
        for (Eigen::Index i = 0; i < x.size(); ++i) {
            seeded(i) = AutoDiffXd(x(i), x.size(), i);
        }
        return seeded;
    }

public:
    // x_dot = f(x)
    template <typename T> using ODEBase = std::function<Eigen::VectorX<T>(const Eigen::VectorX<T> &)>;
    using ODE = ODEBase<double>;
    using AutoDiffODE = ODEBase<AutoDiffXd>;

    /// \brief explicit euler/forward euler
    static Eigen::VectorXd forwardEuler(ODE f, const Eigen::VectorXd &x_k, double dt) {
        // x_{k+1} = x_k + f(x_k)*dt
        return x_k + f(x_k) * dt;
    }

    /// \brief midpoint explicit euler
    static Eigen::VectorXd midpointExplicit(ODE f, const Eigen::VectorXd &x_k, double dt) {
        // x_m = x_k + (dt / 2)* f(x_k)
        // x_{k+1} = x_k + f(x_m)*dt
        Eigen::VectorXd x_m = x_k + dt * f(x_k) / 2;
        return x_k + f(x_m) * dt;
    }

    /// \brief classic fourth-order Runge-Kutta
    static Eigen::VectorXd fourthOrderRungeKutta(ODE f, const Eigen::VectorXd &x_k, double dt) {
        // k1 = dt * f(x_k)
        // k2 = dt * f(x_k + k1 / 2)
        // k3 = dt * f(x_k + k2 / 2)
        // k4 = dt * f(x_k + k3)
        // x_{k+1} = x_k + (k1 + 2*k2 + 2*k3 + k4) / 6
        Eigen::VectorXd k1 = dt * f(x_k);
        Eigen::VectorXd k2 = dt * f(x_k + k1 / 2);
        Eigen::VectorXd k3 = dt * f(x_k + k2 / 2);
        Eigen::VectorXd k4 = dt * f(x_k + k3);
        return x_k + (k1 + 2 * k2 + 2 * k3 + k4) / 6;
    }
    /// \brief implicit (backward) euler
    static Eigen::VectorXd backwardEuler(AutoDiffODE f, const Eigen::VectorXd &x_k, double dt) {
        // f(x_k, x_{k+1}, dt) = x_k + dt * f(x_{k+1}) - x_{k+1} = 0
        auto auto_diff_func = [f, x_k, dt](const Eigen::VectorXd &x) -> ValueAndJacobian {
            const AutoDiffVecXd x_k_next = seedAutoDiff(x);
            AutoDiffVecXd val = x_k + dt * f(x_k_next) - x_k_next;
            return {extractValue(val), extractGradient(val)};
        };
        return newtonsMethod(auto_diff_func, x_k);
    }
    /// \brief implicit midpoint
    static Eigen::VectorXd midpointImplicit(AutoDiffODE f, const Eigen::VectorXd &x_k, double dt) {
        // x_{(k+1)/2} = (x_k + x_{k+1}) / 2
        // f(x_k, x_{k+1}, dt) = x_k + dt * f(x_{(k+1)/2}) - x_{k+1} = 0
        auto auto_diff_func = [f, dt, x_k](const Eigen::VectorXd &x) -> ValueAndJacobian {
            const AutoDiffVecXd x_k_next = seedAutoDiff(x);
            AutoDiffVecXd x_mid = (x_k + x_k_next) / 2;
            AutoDiffVecXd val = x_k + dt * f(x_mid) - x_k_next;
            return {extractValue(val), extractGradient(val)};
        };
        return newtonsMethod(auto_diff_func, x_k);
    }
    /// \brief Hermite Simpson (3rd order)
    static Eigen::VectorXd hermiteSimpson(AutoDiffODE f, const Eigen::VectorXd &x_k, double dt) {
        // x_{(k+1)/2} = (x_k + x_{k+1}) / 2 + (dt / 8) * (f(x_k) - f(x_{k+1}))
        // x_k + (dt / 6) * (f(x_k) + 4*f(x_{(k+1)/2}) + f(x_{k+1})) - x_{k+1} = 0
        auto auto_diff_func = [f, dt, x_k](const Eigen::VectorXd &x) -> ValueAndJacobian {
            const AutoDiffVecXd x_k_next = seedAutoDiff(x);
            AutoDiffVecXd x_k_dot = f(x_k);
            AutoDiffVecXd x_k_next_dot = f(x_k_next);
            AutoDiffVecXd x_mid = (x_k + x_k_next) / 2 + dt * (x_k_dot - x_k_next_dot) / 8;
            AutoDiffVecXd val = x_k + dt * (x_k_dot + 4 * f(x_mid) + x_k_next_dot) / 6 - x_k_next;
            return {extractValue(val), extractGradient(val)};
        };
        return newtonsMethod(auto_diff_func, x_k);
    }
};

} // namespace vernon

#endif
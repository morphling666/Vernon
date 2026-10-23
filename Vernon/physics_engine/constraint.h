#ifndef VERNON_CONSTRAINT_H
#define VERNON_CONSTRAINT_H

#include <Eigen/Eigen>
#include <iostream>
#include <variant>

namespace vernon {
namespace physics {

/// \brief contact force is ortho to contact plane normal (\vec{n})
/// when C_n(q) = n^T (C_a(q) - C_b(q)) = 0, contact force may exist
/// 0 <= lambda_n \bot C_n >= 0
/// partial{C_n(q)} / partial{q} = n^T (J_a(q) - J_b(q))
/// f_n = (J_a - J_b)^T n lambda_n
struct ContactConstraint {
    size_t contactNum() const { return lambda.size(); }
    // lambda_n [c x 1]
    Eigen::VectorXd lambda;
    // J_n = n^T (J_a - J_b) = [c x DoF]
    Eigen::MatrixXd jacobi;
    // normal vectors [c x 6]
    Eigen::MatrixXd normal;
};

/// \brief friction force is direction is oppose with tagent velocity v_f
/// friction should satisfy maximum disspation:
/// argmin{lambda_f}: \dot{q}^T D lambda_f
/// subject to: |lambda_f| <= \mu lambda_n
/// f_t = J_t^T lambda_t
struct FrictionConstraint {
    size_t contactNum() const { return lambda.size() / 2; }
    // lambda_f [2 * c x 1]
    Eigen::VectorXd lambda;
    // transform matrix T [DoF x 3] transform tangent vector to generalized coordinate
    // each jacobi D = T [d1 d2], [Dof x 2]
    // total jacobi J_f is pack D^T in vertical [2 * c x DoF]
    Eigen::MatrixXd jacobi;
    // [d1, d2] [6 x 2 * c]
    Eigen::MatrixXd tangent;
};

struct ContactFrictionConstraint {
    size_t paramNum() const {
        // contact + friction:
        // contact_num + 2 * contact_num
        return 3 * contact.lambda.size();
    }
    size_t contactNum() const { return contact.lambda.size(); }
    ContactConstraint contact;
    FrictionConstraint friction;
    // \mu friction coeff [c x 1]
    Eigen::VectorXd mu;
};

/// \brief joint force is to make multibody satisfy q_min <= q <= q_max
/// upper case: upper(q) = q_max - q >= 0, lambda_upper exist when q_max - q = 0
/// 0 <= lambda_upper \bot upper(q) >= 0
/// f_upper = J_upper^T *  lambda_upper
/// lower case: lower(q) = q - q_min >= 0, lambda_lower exist when q - q_min = 0
/// 0 <= lambda_lower \bot lower(q) >= 0
/// f_lower = J_lower^T *  lambda_lower
/// g(q) = (q_upper - q)(q - q_lower) >= 0, when f = 0, constraint force exist
/// q = q_minus + hq_dot
/// 0 <= g(q) \bot lambda >= 0
struct JointLimitConstraint {
    size_t paramNum() const { return lambda.size(); }
    // lambda [limit x 1]
    Eigen::VectorXd lambda;
    // J_l, [limit x DoF]
    Eigen::MatrixXd jacobi;
};

template <typename... ConstraintT> class Constraints {
    using ConstraintIter = typename std::vector<std::variant<ConstraintT...>>::iterator;
    using ConstraintConstIter = typename std::vector<std::variant<ConstraintT...>>::const_iterator;

public:
    template <typename T> void appendConstraint(const T &constraint) { constraints.emplace_back(constraint); }
    size_t size() const { return constraints.size(); }
    /// \brief return constraint num (Jacobi rows)
    template <typename ConstraintNumFunc> size_t constraintNum(ConstraintNumFunc &&func) const {
        size_t num = 0;
        for (auto &constraint : constraints) {
            num += std::forward<ConstraintNumFunc>(func)(constraint);
        }
        return num;
    }
    ConstraintIter begin() { return constraints.begin(); }
    ConstraintConstIter end() { return constraints.end(); }
    ConstraintConstIter begin() const { return constraints.begin(); }
    ConstraintConstIter end() const { return constraints.end(); }
    void clear() { constraints.clear(); }

private:
    std::vector<std::variant<ConstraintT...>> constraints;
};

// Both MinimumMap and FischerBurmeister are used to solve complement problem 0 <= a \bot b >= 0
class FischerBurmeister {
public:
    // \phi_{FB}(a, rb) = a + rb − \sqrt{a^2 + (rb)^2} = 0.
    static Eigen::VectorXd eval(const Eigen::VectorXd &a, const Eigen::VectorXd &b, const Eigen::VectorXd &r) {
        Eigen::VectorXd res(a.size());
        for (int i = 0; i < a.size(); ++i) {
            res(i) = a(i) + r(i) * b(i) - std::sqrt(a(i) * a(i) + r(i) * r(i) * b(i) * b(i));
        }
        return res;
    }
    static double eval(double a, double b, double r = 1) { return a + r * b - std::sqrt(a * a + r * r * b * b); }
    static Eigen::MatrixXd contactPartialQ(const Eigen::VectorXd &Cn, const Eigen::VectorXd &lambda_n,
                                           const Eigen::MatrixXd &gradient, const Eigen::VectorXd &r) {
        int contact_num = lambda_n.size();
        int dof = gradient.cols();
        Eigen::MatrixXd partial_phi_partial_q(contact_num, dof);
        double epsilon = 1e-8;
        for (int i = 0; i < contact_num; ++i) {
            if (std::abs(Cn(i)) < 1e-6 && (r(i) * lambda_n(i)) < epsilon) {
                partial_phi_partial_q.block(i, 0, 1, dof).setZero();
            } else {
                partial_phi_partial_q.block(i, 0, 1, dof) =
                    (1.0 - Cn(i) / std::sqrt(Cn(i) * Cn(i) + r(i) * r(i) * lambda_n(i) * lambda_n(i))) *
                    gradient.block(i, 0, 1, dof);
            }
            // partial_phi_partial_q.block(i, 0, 1, dof) =
            //     (1.0 - Cn(i) / std::sqrt(Cn(i) * Cn(i) + r(i) * r(i) * lambda_n(i) * lambda_n(i) + epsilon)) *
            //     gradient.block(i, 0, 1, dof);
        }
        return partial_phi_partial_q;
    }
    static Eigen::VectorXd contactPartialLambda(const Eigen::VectorXd &Cn, const Eigen::VectorXd &lambda_n,
                                                const Eigen::VectorXd &r) {
        int contact_num = lambda_n.size();
        Eigen::VectorXd partial_phi_partial_lambda(contact_num);
        double epsilon = 1e-8;
        for (int i = 0; i < contact_num; ++i) {
            if (std::abs(Cn(i)) < 1e-6 && (r(i) * lambda_n(i)) < epsilon) {
                partial_phi_partial_lambda(i) = r(i);
            } else {
                partial_phi_partial_lambda(i) =
                    (1.0 - r(i) * lambda_n(i) / std::sqrt(Cn(i) * Cn(i) + r(i) * r(i) * lambda_n(i) * lambda_n(i))) *
                    r(i);
            }
            // partial_phi_partial_lambda(i) =
            //     (1.0 -
            //      r(i) * lambda_n(i) / std::sqrt(Cn(i) * Cn(i) + r(i) * r(i) * lambda_n(i) * lambda_n(i) + epsilon)) *
            //     r(i);
        }
        return partial_phi_partial_lambda;
    }
    static Eigen::VectorXd evalfrictionW(const Eigen::VectorXd &Dq_dot, const Eigen::VectorXd &lambda_f,
                                         const Eigen::VectorXd &mu, const Eigen::VectorXd &lambda_n,
                                         const Eigen::VectorXd &r) {
        int contact_num = lambda_n.size();
        Eigen::VectorXd w(contact_num);
        for (int i = 0; i < contact_num; ++i) {
            w(i) = frictionW(Dq_dot.segment(2 * i, 2).norm(), lambda_f.segment(2 * i, 2).norm(), mu(i) * lambda_n(i),
                             r.segment(2 * i, 2).norm());
        }
        return w;
    }
    /// `evalfrictionW` for one-dimensional friction, whose force `lambda` is bounded by `|lambda| <= bound` rather than
    /// by a normal force: a joint's dry friction.
    static Eigen::VectorXd evalBoxFrictionW(const Eigen::VectorXd &velocity, const Eigen::VectorXd &lambda,
                                            const Eigen::VectorXd &bound, const Eigen::VectorXd &r) {
        Eigen::VectorXd w(lambda.size());
        for (int i = 0; i < lambda.size(); ++i) {
            w(i) = frictionW(std::abs(velocity(i)), std::abs(lambda(i)), bound(i), r(i));
        }
        return w;
    }

private:
    /// The ratio of the sliding speed to the friction force magnitude at the Fischer-Burmeister projection of a
    /// friction block sliding at `speed` under force `force` of bound `bound`.
    static double frictionW(double speed, double force, double bound, double r) {
        double fb_val = FischerBurmeister::eval(speed, bound - force, r);
        return (speed - fb_val) / (force + fb_val / r + 1e-10);
    }
};

class MinimumMap {
public:
    // \phi_{min}(a, rb) = min(a, rb) = 0.
    static Eigen::VectorXd eval(const Eigen::VectorXd &a, const Eigen::VectorXd &b, const Eigen::VectorXd &r) {
        Eigen::VectorXd res(a.size());
        for (int i = 0; i < a.size(); ++i) {
            res(i) = std::min(a(i), b(i));
        }
        return res;
    }
    static double eval(double a, double b, double r = 1) { return std::min(a, r * b); }
    static Eigen::MatrixXd contactPartialQ(const Eigen::VectorXd &Cn, const Eigen::VectorXd &lambda_n,
                                           const Eigen::MatrixXd &gradient, const Eigen::VectorXd &r) {
        int contact_num = lambda_n.size();
        int dof = gradient.cols();
        Eigen::MatrixXd partial_phi_partial_q(contact_num, dof);
        partial_phi_partial_q.setZero();
        for (int i = 0; i < contact_num; ++i) {
            if (Cn(i) < r(i) * lambda_n(i) + 1e-10) {
                partial_phi_partial_q.block(i, 0, 1, dof) = gradient.block(i, 0, 1, dof);
            }
        }
        return partial_phi_partial_q;
    }
    static Eigen::VectorXd contactPartialLambda(const Eigen::VectorXd &Cn, const Eigen::VectorXd &lambda_n,
                                                const Eigen::VectorXd &r) {
        int contact_num = lambda_n.size();
        Eigen::VectorXd partial_phi_partial_lambda(contact_num);
        for (int i = 0; i < contact_num; ++i) {
            if (Cn(i) < r(i) * lambda_n(i) + 1e-10) {
                partial_phi_partial_lambda(i) = 0;
            } else {
                partial_phi_partial_lambda(i) = r(i);
            }
        }
        return partial_phi_partial_lambda;
    }
    static Eigen::VectorXd evalfrictionW(const Eigen::VectorXd &Dq_dot, const Eigen::VectorXd &lambda_f,
                                         const Eigen::VectorXd &mu, const Eigen::VectorXd &lambda_n,
                                         const Eigen::VectorXd &r) {
        int contact_num = lambda_n.size();
        Eigen::VectorXd w(contact_num);
        for (int i = 0; i < contact_num; ++i) {
            double scale_factor = r.segment(2 * i, 2).norm();
            double left_hand = Dq_dot.segment(2 * i, 2).norm();
            double right_hand = scale_factor * (mu(i) * lambda_n(i) - lambda_f.segment(2 * i, 2).norm());
            if (left_hand < right_hand + 1e-10) {
                w(i) = 0;
            } else {
                w(i) = (left_hand - right_hand) / (mu(i) * lambda_n(i));
            }
        }
        return w;
    }
};

} // namespace physics
} // namespace vernon

#endif
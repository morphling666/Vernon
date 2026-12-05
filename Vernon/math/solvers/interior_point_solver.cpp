#include "interior_point_solver.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/SparseCholesky>
#include <Eigen/SparseCore>

#include "math/solvers/program_model.h"
#include "utils/format.hpp"

namespace vernon {

namespace {

using internal::ProgramModel;
using Triplets = std::vector<Eigen::Triplet<double>>;
using RowMajorSparse = Eigen::SparseMatrix<double, Eigen::RowMajor>;
using Ldlt = Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>, Eigen::Upper>;

struct Settings {
    int max_iterations{300};
    double tol{1e-8};
    double constraint_tol{1e-8};
    double mu_init{0.1};
    int verbose{0};
};

// Bounds at or beyond this magnitude are infinite (IPOPT's nlp_lower_bound_inf / nlp_upper_bound_inf).
constexpr double kInfiniteBound = 1e19;
// Gradient-based scaling (IPOPT's nlp_scaling_max_gradient): the objective and every constraint row are scaled so
// that their gradient at the initial point is at most this large.
constexpr double kMaxGradient = 100.0;
// Monotone barrier update: once the barrier problem is solved to kBarrierTol * rho,
// rho <- max(rho_min, min(kBarrierKappa * rho, rho^kBarrierTheta)).
constexpr double kBarrierKappa = 0.2;
constexpr double kBarrierTheta = 1.5;
constexpr double kBarrierTol = 10.0;
// Fraction-to-boundary rule: slacks and multipliers keep at least 1 - max(kMinFraction, 1 - rho) of their value.
constexpr double kMinFraction = 0.99;
// Multipliers are kept within [rho / (k s), k rho / s] so they cannot drift arbitrarily far from the central path.
constexpr double kMultiplierSafeguard = 1e10;
// Inertia correction: first shift, growth while the inertia is wrong, and decay of the last shift.
constexpr double kFirstShift = 1e-4;
constexpr double kMinShift = 1e-20;
constexpr double kMaxShift = 1e40;
// Always-on regularization of the primal block and (negative) of the equality block. Both only make the Newton
// step inexact; the KKT point the iteration converges to is unchanged.
constexpr double kPrimalRegularization = 1e-10;
constexpr double kDualRegularization = 1e-10;
// Filter line search.
constexpr double kThetaMaxFactor = 1e4;
constexpr double kThetaMinFactor = 1e-4;
constexpr double kGammaTheta = 1e-5;
constexpr double kGammaPhi = 1e-8;
constexpr double kSwitchDelta = 1.0;
constexpr double kSwitchTheta = 1.1;
constexpr double kSwitchPhi = 2.3;
constexpr double kArmijo = 1e-4;
constexpr double kGammaAlpha = 0.05;
constexpr double kBacktrack = 0.5;
constexpr double kMinStep = 1e-14;
constexpr int kMaxSecondOrderCorrections = 4;
constexpr double kSecondOrderKappa = 0.99;
// Feasibility restoration ends once the point is acceptable to the filter and the infeasibility has dropped to
// this fraction of its value when restoration started.
constexpr double kRestorationReduction = 0.9;
// Initial point: distance from variable bounds and smallest slack, initial inequality multipliers, and the largest
// least-squares equality multiplier estimate that is used rather than zero.
constexpr double kBoundPush = 1e-2;
constexpr double kInitialMultiplier = 1.0;
constexpr double kMaxInitialMultiplier = 1e3;
// Dual residuals are scaled down when the multipliers are large (IPOPT's s_max).
constexpr double kDualScale = 100.0;

Settings parseSettings(const SolverOptions *options) {
    Settings settings;
    const auto &values = options->getOptions(InteriorPointSolver::id());
    auto read = [&values](const std::string &key, auto &target) {
        auto it = values.find(key);
        if (it != values.end() && std::holds_alternative<std::decay_t<decltype(target)>>(it->second)) {
            target = std::get<std::decay_t<decltype(target)>>(it->second);
        }
    };
    read("max_iterations", settings.max_iterations);
    read("tol", settings.tol);
    read("constraint_tol", settings.constraint_tol);
    read("mu_init", settings.mu_init);
    read("verbose", settings.verbose);
    return settings;
}

double infNorm(const Eigen::VectorXd &v) { return v.size() > 0 ? v.lpNorm<Eigen::Infinity>() : 0.0; }

/// scale * sign * (value - bound), where value is a constraint row (row == true) or a variable. Inequalities
/// require it to be >= 0 (sign +1 for a lower, -1 for an upper bound); equalities require it to be 0 (sign +1).
struct Entry {
    bool row;
    int index;
    double sign;
    double bound;
    double scale;
};

/// Inequalities on rows get a slack s with g(x) - s = 0, s >= 0. Inequalities on variables are handled directly:
/// their "slack" is g(x) itself, so they never contribute to the infeasibility.
struct Structure {
    std::vector<Entry> equalities;
    std::vector<Entry> inequalities;
};

Structure classify(const ProgramModel &model, const Eigen::VectorXd &row_scale) {
    Structure structure;
    auto add = [&structure](bool row, int index, double lower, double upper, double scale) {
        lower = lower <= -kInfiniteBound ? -std::numeric_limits<double>::infinity() : lower;
        upper = upper >= kInfiniteBound ? std::numeric_limits<double>::infinity() : upper;
        if (std::isfinite(lower) && lower == upper) {
            structure.equalities.push_back({row, index, 1.0, lower, scale});
            return;
        }
        if (std::isfinite(lower)) {
            structure.inequalities.push_back({row, index, 1.0, lower, scale});
        }
        if (std::isfinite(upper)) {
            structure.inequalities.push_back({row, index, -1.0, upper, scale});
        }
    };
    for (int r = 0; r < model.numRows(); ++r) {
        add(true, r, model.rowLower()(r), model.rowUpper()(r), row_scale(r));
    }
    for (int i = 0; i < model.numVars(); ++i) {
        add(false, i, model.lowerBound()(i), model.upperBound()(i), 1.0);
    }
    return structure;
}

Eigen::VectorXd entryValues(const std::vector<Entry> &entries, const Eigen::VectorXd &x,
                            const Eigen::VectorXd &row_values) {
    Eigen::VectorXd values(static_cast<Eigen::Index>(entries.size()));
    for (size_t k = 0; k < entries.size(); ++k) {
        const Entry &entry = entries[k];
        const double value = entry.row ? row_values(entry.index) : x(entry.index);
        values(static_cast<Eigen::Index>(k)) = entry.scale * entry.sign * (value - entry.bound);
    }
    return values;
}

RowMajorSparse entryJacobian(const std::vector<Entry> &entries, const RowMajorSparse &rows, int n) {
    Triplets triplets;
    for (size_t k = 0; k < entries.size(); ++k) {
        const Entry &entry = entries[k];
        const auto row = static_cast<int>(k);
        if (!entry.row) {
            triplets.emplace_back(row, entry.index, entry.sign);
            continue;
        }
        for (RowMajorSparse::InnerIterator it(rows, entry.index); it; ++it) {
            triplets.emplace_back(row, static_cast<int>(it.col()), entry.scale * entry.sign * it.value());
        }
    }
    RowMajorSparse jacobian(static_cast<Eigen::Index>(entries.size()), n);
    jacobian.setFromTriplets(triplets.begin(), triplets.end());
    return jacobian;
}

/// Function values at x of the scaled problem: cost f, equality residuals c(x) and inequality values g(x), plus
/// the violation of the unscaled constraints.
struct Point {
    Eigen::VectorXd x;
    ProgramModel::Linearization lin;
    double f{0.0};
    Eigen::VectorXd gradient;
    Eigen::VectorXd c;
    Eigen::VectorXd g;
    double violation{0.0};
};

Point evaluate(const ProgramModel &model, const Structure &structure, double cost_scale, Eigen::VectorXd x,
               bool with_derivatives) {
    Point point;
    point.x = std::move(x);
    point.lin = model.linearize(point.x, with_derivatives);
    point.f = cost_scale * point.lin.cost;
    point.gradient = cost_scale * point.lin.cost_gradient;
    point.c = entryValues(structure.equalities, point.x, point.lin.row_values);
    point.g = entryValues(structure.inequalities, point.x, point.lin.row_values);
    for (size_t k = 0; k < structure.equalities.size(); ++k) {
        point.violation =
            std::max(point.violation, std::abs(point.c(static_cast<Eigen::Index>(k))) / structure.equalities[k].scale);
    }
    for (size_t j = 0; j < structure.inequalities.size(); ++j) {
        point.violation =
            std::max(point.violation, -point.g(static_cast<Eigen::Index>(j)) / structure.inequalities[j].scale);
    }
    return point;
}

Eigen::VectorXd initialPoint(const ProgramModel &model, const Eigen::VectorXd &guess) {
    Eigen::VectorXd x = guess.unaryExpr([](double v) { return std::isnan(v) ? 0.0 : v; });
    for (int i = 0; i < model.numVars(); ++i) {
        const double lower =
            model.lowerBound()(i) <= -kInfiniteBound ? -std::numeric_limits<double>::infinity() : model.lowerBound()(i);
        const double upper =
            model.upperBound()(i) >= kInfiniteBound ? std::numeric_limits<double>::infinity() : model.upperBound()(i);
        if (lower == upper) {
            x(i) = lower;
            continue;
        }
        double push_lower = std::isfinite(lower) ? kBoundPush * std::max(1.0, std::abs(lower)) : 0.0;
        double push_upper = std::isfinite(upper) ? kBoundPush * std::max(1.0, std::abs(upper)) : 0.0;
        if (std::isfinite(lower) && std::isfinite(upper)) {
            push_lower = std::min(push_lower, kBoundPush * (upper - lower));
            push_upper = std::min(push_upper, kBoundPush * (upper - lower));
        }
        x(i) = std::clamp(x(i), lower + push_lower, upper - push_upper);
    }
    return x;
}

bool hasExpectedInertia(const Ldlt &ldlt, int n, int m) {
    if (ldlt.info() != Eigen::Success) {
        return false;
    }
    int positive = 0;
    int negative = 0;
    for (Eigen::Index i = 0; i < ldlt.vectorD().size(); ++i) {
        const double d = ldlt.vectorD()(i);
        if (d > 0.0) {
            ++positive;
        } else if (d < 0.0) {
            ++negative;
        } else {
            return false;
        }
    }
    return positive == n && negative == m;
}

/// Largest alpha in (0, 1] with v + alpha dv >= (1 - tau) v.
double fractionToBoundary(const Eigen::VectorXd &v, const Eigen::VectorXd &dv, double tau) {
    double alpha = 1.0;
    for (Eigen::Index i = 0; i < v.size(); ++i) {
        if (dv(i) < 0.0) {
            alpha = std::min(alpha, -tau * v(i) / dv(i));
        }
    }
    return alpha;
}

} // namespace

InteriorPointSolver::InteriorPointSolver() : SolverBase(id(), &is_available) {}

InteriorPointSolver::~InteriorPointSolver() = default;

SolverId InteriorPointSolver::id() {
    static const SolverId singleton("InteriorPoint");
    return singleton;
}

bool InteriorPointSolver::is_available() { return true; }

void InteriorPointSolver::solveImpl(const MathematicalProgram &prog, const Eigen::VectorXd &initial_guess,
                                    const SolverOptions *options, MathematicalProgramResult *result) const {
    const Settings settings = parseSettings(options);
    const ProgramModel model(prog);
    if (!model.boundsConsistent()) {
        result->set_optimal_cost(MathematicalProgram::kGlobalInfeasibleCost);
        result->set_solution_result(SolutionResult::InfeasibleConstraints);
        return;
    }
    const int n = model.numVars();
    const auto &elements = model.elements();

    Eigen::VectorXd x0 = initialPoint(model, initial_guess);
    double cost_scale = 1.0;
    Eigen::VectorXd row_scale = Eigen::VectorXd::Ones(model.numRows());
    {
        const ProgramModel::Linearization lin = model.linearize(x0, true);
        const double gradient = infNorm(lin.cost_gradient);
        if (gradient > kMaxGradient) {
            cost_scale = kMaxGradient / gradient;
        }
        Eigen::VectorXd row_gradient = Eigen::VectorXd::Zero(model.numRows());
        for (const auto &t : lin.jacobian) {
            row_gradient(t.row()) = std::max(row_gradient(t.row()), std::abs(t.value()));
        }
        for (int r = 0; r < model.numRows(); ++r) {
            if (row_gradient(r) > kMaxGradient) {
                row_scale(r) = kMaxGradient / row_gradient(r);
            }
        }
    }
    const Structure structure = classify(model, row_scale);
    const auto m = static_cast<int>(structure.equalities.size());
    const auto p = static_cast<int>(structure.inequalities.size());
    auto has_slack = [&structure](Eigen::Index j) { return structure.inequalities[static_cast<size_t>(j)].row; };

    Point point = evaluate(model, structure, cost_scale, std::move(x0), true);
    Eigen::VectorXd s = point.g;
    for (int j = 0; j < p; ++j) {
        if (has_slack(j)) {
            s(j) = std::max(s(j), kBoundPush);
        }
    }
    Eigen::VectorXd lambda = Eigen::VectorXd::Constant(p, kInitialMultiplier);
    Eigen::VectorXd mu = Eigen::VectorXd::Zero(m);
    double rho = settings.mu_init;
    const double rho_min = 0.1 * std::min(settings.tol, settings.constraint_tol);

    // Infeasibility of the scaled problem; inequalities on variables never contribute.
    auto infeasibility = [&](const Point &at, const Eigen::VectorXd &at_s) {
        double theta = at.c.lpNorm<1>();
        for (int j = 0; j < p; ++j) {
            if (has_slack(j)) {
                theta += std::abs(at.g(j) - at_s(j));
            }
        }
        return theta;
    };
    auto barrier = [&](const Point &at, const Eigen::VectorXd &at_s) { return at.f - rho * at_s.array().log().sum(); };
    const double theta0 = infeasibility(point, s);
    const double theta_max = kThetaMaxFactor * std::max(1.0, theta0);
    const double theta_min = kThetaMinFactor * std::max(1.0, theta0);
    std::vector<std::pair<double, double>> filter;
    auto in_filter = [&filter](double theta, double phi) {
        return std::any_of(filter.begin(), filter.end(),
                           [&](const auto &entry) { return theta >= entry.first && phi >= entry.second; });
    };
    bool restoring = false;
    double restoration_theta = 0.0;
    Eigen::VectorXd restoration_x;

    SolutionResult status = SolutionResult::IterationLimit;
    double last_shift = 0.0;
    Ldlt ldlt;
    for (int iteration = 0; iteration < settings.max_iterations; ++iteration) {
        RowMajorSparse rows(model.numRows(), n);
        rows.setFromTriplets(point.lin.jacobian.begin(), point.lin.jacobian.end());
        const RowMajorSparse Je = entryJacobian(structure.equalities, rows, n);
        const RowMajorSparse Jg = entryJacobian(structure.inequalities, rows, n);

        if (iteration == 0 && m > 0) {
            // Least-squares equality multipliers: min |grad f + Je' mu - Jg' lambda| over mu.
            Triplets triplets;
            for (int i = 0; i < n; ++i) {
                triplets.emplace_back(i, i, 1.0);
            }
            for (int k = 0; k < m; ++k) {
                for (RowMajorSparse::InnerIterator it(Je, k); it; ++it) {
                    triplets.emplace_back(static_cast<int>(it.col()), n + k, it.value());
                }
                triplets.emplace_back(n + k, n + k, -kDualRegularization);
            }
            Eigen::SparseMatrix<double> K(n + m, n + m);
            K.setFromTriplets(triplets.begin(), triplets.end());
            ldlt.compute(K);
            if (ldlt.info() == Eigen::Success) {
                Eigen::VectorXd rhs = Eigen::VectorXd::Zero(n + m);
                rhs.head(n) = -(point.gradient - Jg.transpose() * lambda);
                const Eigen::VectorXd estimate = ldlt.solve(rhs).tail(m);
                if (estimate.allFinite() && infNorm(estimate) <= kMaxInitialMultiplier) {
                    mu = estimate;
                }
            }
        }

        const Eigen::VectorXd r_g = point.g - s;
        const Eigen::VectorXd r_x = point.gradient + Je.transpose() * mu - Jg.transpose() * lambda;
        const double multipliers = mu.lpNorm<1>() + lambda.lpNorm<1>();
        const double dual_scale = std::max(kDualScale, multipliers / std::max(1, m + p)) / kDualScale;
        const double complementarity_scale = std::max(kDualScale, lambda.lpNorm<1>() / std::max(1, p)) / kDualScale;
        const double dual_error = infNorm(r_x) / dual_scale;
        const double primal_error = std::max(infNorm(point.c), infNorm(r_g));
        const double complementarity = infNorm(s.cwiseProduct(lambda)) / complementarity_scale;
        if (dual_error <= settings.tol && complementarity <= settings.tol && primal_error <= settings.tol &&
            point.violation <= settings.constraint_tol) {
            status = SolutionResult::SolutionFound;
            break;
        }
        // Each barrier problem only has to be solved to a tolerance proportional to its rho; a new barrier problem
        // starts with an empty filter.
        while (!restoring && rho > rho_min &&
               std::max({dual_error, primal_error,
                         infNorm((s.cwiseProduct(lambda).array() - rho).matrix()) / complementarity_scale}) <=
                   kBarrierTol * rho) {
            rho = std::max(rho_min, std::min(kBarrierKappa * rho, std::pow(rho, kBarrierTheta)));
            filter.clear();
        }
        const double tau = std::max(kMinFraction, 1.0 - rho);

        // Lagrangian f + mu'c - lambda'g as multipliers of the model rows, for the element Hessians.
        Eigen::VectorXd row_multipliers = Eigen::VectorXd::Zero(model.numRows());
        for (int k = 0; k < m; ++k) {
            const Entry &entry = structure.equalities[static_cast<size_t>(k)];
            if (entry.row) {
                row_multipliers(entry.index) += entry.scale * mu(k);
            }
        }
        for (int j = 0; j < p; ++j) {
            const Entry &entry = structure.inequalities[static_cast<size_t>(j)];
            if (entry.row) {
                row_multipliers(entry.index) -= entry.scale * entry.sign * lambda(j);
            }
        }

        // Condensed KKT system (ds, dlambda eliminated, W = lambda / s), upper triangle:
        //   [H + Jg' W Jg + shift I   Je'] [dx ]   [-grad phi - Jg' W r_g]
        //   [Je                       -eps] [dmu] = [-c                   ]
        // It has the inertia (n, m, 0) exactly when the Hessian reduced to the equality null space is positive
        // definite; otherwise the shift grows until it has.
        // Restoration steps replace the Lagrangian Hessian by the proximity term sqrt(rho) D^2 of IPOPT's
        // restoration phase, D = diag(min(1, 1 / |x_R|)) at the point x_R where restoration started; with the
        // objective gone, the Lagrangian Hessian alone can be flat along the constraints and send the step far away.
        const Eigen::VectorXd W = lambda.cwiseQuotient(s);
        Triplets base;
        if (restoring) {
            for (int i = 0; i < n; ++i) {
                const double d = std::min(1.0, 1.0 / std::max(std::abs(restoration_x(i)), 1e-300));
                base.emplace_back(i, i, std::sqrt(rho) * d * d);
            }
        } else {
            base = model.convexQuadraticHessianTriplets();
            for (auto &t : base) {
                t = Eigen::Triplet<double>(t.row(), t.col(), cost_scale * t.value());
            }
        }
        for (size_t e = 0; !restoring && e < elements.size(); ++e) {
            const auto &vars = elements[e].vars;
            Eigen::MatrixXd block = model.elementHessian(e, point.x, row_multipliers);
            if (elements[e].kind == ProgramModel::Element::Kind::Cost) {
                block *= cost_scale;
            }
            for (size_t r = 0; r < vars.size(); ++r) {
                for (size_t c = 0; c < vars.size(); ++c) {
                    if (vars[r] <= vars[c]) {
                        base.emplace_back(vars[r], vars[c],
                                          block(static_cast<Eigen::Index>(r), static_cast<Eigen::Index>(c)));
                    }
                }
            }
        }
        for (int j = 0; j < p; ++j) {
            for (RowMajorSparse::InnerIterator a(Jg, j); a; ++a) {
                for (RowMajorSparse::InnerIterator b(Jg, j); b; ++b) {
                    if (a.col() <= b.col()) {
                        base.emplace_back(static_cast<int>(a.col()), static_cast<int>(b.col()),
                                          W(j) * a.value() * b.value());
                    }
                }
            }
        }
        for (int k = 0; k < m; ++k) {
            for (RowMajorSparse::InnerIterator it(Je, k); it; ++it) {
                base.emplace_back(static_cast<int>(it.col()), n + k, it.value());
            }
            base.emplace_back(n + k, n + k, -kDualRegularization);
        }
        auto factorize = [&](double shift) {
            Triplets triplets = base;
            for (int i = 0; i < n; ++i) {
                triplets.emplace_back(i, i, kPrimalRegularization + shift);
            }
            Eigen::SparseMatrix<double> K(n + m, n + m);
            K.setFromTriplets(triplets.begin(), triplets.end());
            ldlt.compute(K);
            return hasExpectedInertia(ldlt, n, m);
        };
        double shift = 0.0;
        if (!factorize(shift)) {
            shift = last_shift == 0.0 ? kFirstShift : std::max(kMinShift, last_shift / 3.0);
            while (!factorize(shift) && shift <= kMaxShift) {
                shift *= last_shift == 0.0 ? 100.0 : 8.0;
            }
            if (shift > kMaxShift) {
                status = SolutionResult::SolverSpecificError;
                break;
            }
            last_shift = shift;
        }

        // Gradient of the barrier objective f - rho * sum(log s) after eliminating ds = Jg dx + r_g. Restoration
        // steps only aim at feasibility, so they drop it.
        const Eigen::VectorXd barrier_gradient =
            point.gradient + Je.transpose() * mu - Jg.transpose() * (rho * s.cwiseInverse());
        auto solve_step = [&](const Eigen::VectorXd &c_target, const Eigen::VectorXd &g_target, Eigen::VectorXd *dx,
                              Eigen::VectorXd *dmu, Eigen::VectorXd *ds) {
            Eigen::VectorXd rhs(n + m);
            rhs.head(n) = -Jg.transpose() * W.cwiseProduct(g_target);
            if (!restoring) {
                rhs.head(n) -= barrier_gradient;
            }
            rhs.tail(m) = -c_target;
            const Eigen::VectorXd solution = ldlt.solve(rhs);
            *dx = solution.head(n);
            *dmu = solution.tail(m);
            *ds = Jg * *dx + g_target;
        };
        Eigen::VectorXd dx;
        Eigen::VectorXd dmu;
        Eigen::VectorXd ds;
        solve_step(point.c, r_g, &dx, &dmu, &ds);
        Eigen::VectorXd dlambda = Eigen::VectorXd::Zero(p);
        if (!restoring) {
            dlambda = rho * s.cwiseInverse() - lambda - W.cwiseProduct(ds);
        } else {
            dmu.setZero();
        }
        if (!dx.allFinite()) {
            status = SolutionResult::SolverSpecificError;
            break;
        }
        const double alpha_max = fractionToBoundary(s, ds, tau);
        const double alpha_dual = fractionToBoundary(lambda, dlambda, tau);

        const double theta = infeasibility(point, s);
        const double phi = barrier(point, s);
        const double phi_slope = point.gradient.dot(dx) - rho * ds.cwiseQuotient(s).sum();
        // Relaxed by the rounding error of phi (Waechter & Biegler 2006, Sec. 3.9): near the solution the predicted
        // decrease falls below it and the exact test would reject every step.
        const double roundoff = 10.0 * std::numeric_limits<double>::epsilon() * std::abs(phi);

        Point trial;
        Eigen::VectorXd trial_s;
        // Slacks of inequalities on variables are g(x) itself; a trial that leaves their interior through rounding
        // is rejected.
        auto make_trial = [&](const Eigen::VectorXd &step_x, const Eigen::VectorXd &step_s, double alpha) {
            trial = evaluate(model, structure, cost_scale, point.x + alpha * step_x, false);
            trial_s = s + alpha * step_s;
            for (int j = 0; j < p; ++j) {
                if (!has_slack(j)) {
                    trial_s(j) = trial.g(j);
                }
            }
            return std::isfinite(trial.f) && (p == 0 || trial_s.minCoeff() > 0.0);
        };
        bool f_type = false;
        auto acceptable = [&](double alpha) {
            const double trial_theta = infeasibility(trial, trial_s);
            if (restoring) {
                return trial_theta <= (1.0 - kGammaTheta) * theta;
            }
            const double trial_phi = barrier(trial, trial_s);
            if (!std::isfinite(trial_phi) || trial_theta > theta_max || in_filter(trial_theta, trial_phi)) {
                return false;
            }
            const bool switching = phi_slope < 0.0 && alpha * std::pow(-phi_slope, kSwitchPhi) >
                                                          kSwitchDelta * std::pow(theta, kSwitchTheta);
            f_type = switching && theta <= theta_min;
            if (f_type) {
                return trial_phi - phi <= kArmijo * alpha * phi_slope + roundoff;
            }
            return trial_theta <= (1.0 - kGammaTheta) * theta || trial_phi - phi <= -kGammaPhi * theta + roundoff;
        };

        double alpha_min = kGammaTheta;
        if (!restoring && phi_slope < 0.0) {
            alpha_min = std::min(kGammaTheta, kGammaPhi * theta / -phi_slope);
            if (theta <= theta_min) {
                alpha_min = std::min(alpha_min,
                                     kSwitchDelta * std::pow(theta, kSwitchTheta) / std::pow(-phi_slope, kSwitchPhi));
            }
        }
        alpha_min = std::max(kGammaAlpha * alpha_min, kMinStep);

        double alpha = alpha_max;
        bool accepted = false;
        bool corrected = false;
        for (; alpha >= alpha_min; alpha *= kBacktrack) {
            const bool valid = make_trial(dx, ds, alpha);
            if (valid && acceptable(alpha)) {
                accepted = true;
                break;
            }
            if (restoring || !valid || alpha != alpha_max || infeasibility(trial, trial_s) < theta) {
                continue;
            }
            // Second-order correction (Waechter & Biegler 2006, Sec. 2.4): a rejected first trial that increased the
            // infeasibility is corrected with the same factorization for the constraint curvature it ran into.
            // Without it the filter can reject Newton steps near feasibility (Maratos effect).
            Eigen::VectorXd c_soc = alpha * point.c + trial.c;
            Eigen::VectorXd g_soc = alpha * r_g + (trial.g - trial_s);
            double theta_soc = theta;
            for (int correction = 0; correction < kMaxSecondOrderCorrections; ++correction) {
                Eigen::VectorXd dx_soc;
                Eigen::VectorXd dmu_soc;
                Eigen::VectorXd ds_soc;
                solve_step(c_soc, g_soc, &dx_soc, &dmu_soc, &ds_soc);
                const double alpha_soc = fractionToBoundary(s, ds_soc, tau);
                if (!make_trial(dx_soc, ds_soc, alpha_soc)) {
                    break;
                }
                if (acceptable(alpha)) {
                    dx = std::move(dx_soc);
                    alpha = alpha_soc;
                    accepted = true;
                    corrected = true;
                    break;
                }
                const double trial_theta = infeasibility(trial, trial_s);
                if (trial_theta > kSecondOrderKappa * theta_soc) {
                    break;
                }
                theta_soc = trial_theta;
                c_soc = alpha_soc * c_soc + trial.c;
                g_soc = alpha_soc * g_soc + (trial.g - trial_s);
            }
            if (accepted) {
                break;
            }
        }

        if (settings.verbose != 0) {
            utils::println("ip {:3d}{}: cost={:.6e} violation={:.2e} dual={:.2e} compl={:.2e} rho={:.1e} "
                           "shift={:.1e} alpha={:.2e}{}",
                           iteration, restoring ? "r" : " ", point.f / cost_scale, point.violation, dual_error,
                           complementarity, rho, shift, accepted ? alpha : 0.0, corrected ? " soc" : "");
        }
        if (!accepted) {
            if (restoring) {
                status = point.violation > settings.constraint_tol ? SolutionResult::InfeasibleConstraints
                                                                   : SolutionResult::SolverSpecificError;
                break;
            }
            // Feasibility restoration: the filter cannot make progress from here, so the next iterations only
            // reduce the infeasibility, starting from the same point.
            filter.emplace_back((1.0 - kGammaTheta) * theta, phi - kGammaPhi * theta);
            restoring = true;
            restoration_theta = theta;
            restoration_x = point.x;
            continue;
        }

        if (restoring) {
            const double trial_theta = infeasibility(trial, trial_s);
            if (!in_filter(trial_theta, barrier(trial, trial_s)) &&
                trial_theta <= kRestorationReduction * restoration_theta) {
                restoring = false;
            }
        } else if (!f_type) {
            filter.emplace_back((1.0 - kGammaTheta) * theta, phi - kGammaPhi * theta);
        }
        s = trial_s;
        mu += alpha * dmu;
        lambda += alpha_dual * dlambda;
        for (int j = 0; j < p; ++j) {
            lambda(j) = std::clamp(lambda(j), rho / (kMultiplierSafeguard * s(j)), kMultiplierSafeguard * rho / s(j));
        }
        point = evaluate(model, structure, cost_scale, std::move(trial.x), true);
    }

    const Eigen::VectorXd x = model.clampToBounds(point.x);
    result->set_x_val(x);
    result->set_optimal_cost(model.cost(x));
    result->set_solution_result(status);
}

} // namespace vernon

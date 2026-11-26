#include "program_model.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "math/autodiff.h"

namespace vernon::internal {

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
// Relative central-difference step on autodiff gradients.
constexpr double kHessianDifferenceStep = 1e-5;

Eigen::VectorXd gather(const Eigen::VectorXd &x, const std::vector<int> &vars) {
    Eigen::VectorXd local(vars.size());
    for (size_t i = 0; i < vars.size(); ++i) {
        local(static_cast<Eigen::Index>(i)) = x(vars[i]);
    }
    return local;
}

AutoDiffVecXd seed(const Eigen::VectorXd &x, const std::vector<int> &vars) {
    const auto k = static_cast<Eigen::Index>(vars.size());
    AutoDiffVecXd local(k);
    for (Eigen::Index i = 0; i < k; ++i) {
        local(i).value() = x(vars[static_cast<size_t>(i)]);
        local(i).derivatives() = Eigen::VectorXd::Unit(k, i);
    }
    return local;
}

/// Rows x k derivative of an autodiff output; outputs that do not depend on the input carry no derivatives.
Eigen::MatrixXd localJacobian(const AutoDiffVecXd &y, Eigen::Index k) {
    Eigen::MatrixXd jacobian = Eigen::MatrixXd::Zero(y.size(), k);
    for (Eigen::Index r = 0; r < y.size(); ++r) {
        if (y(r).derivatives().size() == k) {
            jacobian.row(r) = y(r).derivatives().transpose();
        }
    }
    return jacobian;
}

} // namespace

ProgramModel::ProgramModel(const MathematicalProgram &prog)
    : num_vars_(prog.num_vars()), lower_(Eigen::VectorXd::Constant(prog.num_vars(), -kInf)),
      upper_(Eigen::VectorXd::Constant(prog.num_vars(), kInf)) {
    for (const auto &binding : prog.bounding_box_constraints()) {
        const std::vector<int> vars = indicesOf(prog, binding.variables());
        const auto &lb = binding.evaluator()->lower_bound();
        const auto &ub = binding.evaluator()->upper_bound();
        for (size_t i = 0; i < vars.size(); ++i) {
            const auto k = static_cast<Eigen::Index>(i);
            lower_(vars[i]) = std::max(lower_(vars[i]), lb(k));
            upper_(vars[i]) = std::min(upper_(vars[i]), ub(k));
        }
    }
    for (int i = 0; i < num_vars_; ++i) {
        if (std::isfinite(lower_(i)) || std::isfinite(upper_(i))) {
            bounded_vars_.push_back(i);
        }
    }

    for (const auto &binding : prog.linear_equality_constraints()) {
        addRows(prog, binding.evaluator(), binding.variables(), true);
    }
    for (const auto &binding : prog.linear_constraints()) {
        addRows(prog, binding.evaluator(), binding.variables(), true);
    }
    for (const auto &binding : prog.generic_constraints()) {
        const bool linear = dynamic_cast<const LinearConstraint *>(binding.evaluator().get()) != nullptr;
        addRows(prog, binding.evaluator(), binding.variables(), linear);
    }

    auto add_generic_cost = [this](const std::shared_ptr<Cost> &evaluator, std::vector<int> vars) {
        CostTerm term{CostTerm::Kind::Generic, evaluator, std::move(vars)};
        term.element = static_cast<int>(elements_.size());
        elements_.push_back({Element::Kind::Cost, term.vars});
        element_evaluators_.push_back(evaluator);
        costs_.push_back(std::move(term));
    };
    for (const auto &binding : prog.linear_costs()) {
        CostTerm term{CostTerm::Kind::Linear, binding.evaluator(), indicesOf(prog, binding.variables())};
        term.b = binding.evaluator()->a();
        term.c = binding.evaluator()->b();
        costs_.push_back(std::move(term));
    }
    for (const auto &binding : prog.quadratic_costs()) {
        const auto &cost = *binding.evaluator();
        std::vector<int> vars = indicesOf(prog, binding.variables());
        if (!cost.isConvex()) {
            add_generic_cost(binding.evaluator(), std::move(vars));
            continue;
        }
        CostTerm term{CostTerm::Kind::ConvexQuadratic, binding.evaluator(), std::move(vars)};
        term.Q = 0.5 * (cost.Q() + cost.Q().transpose());
        term.b = cost.b();
        term.c = cost.c();
        for (Eigen::Index r = 0; r < term.Q.rows(); ++r) {
            for (Eigen::Index s = 0; s < term.Q.cols(); ++s) {
                const int i = term.vars[static_cast<size_t>(r)];
                const int j = term.vars[static_cast<size_t>(s)];
                // Q is symmetric, so the global lower entries are the mirrors of visited upper ones.
                if (i <= j && term.Q(r, s) != 0.0) {
                    quadratic_hessian_.emplace_back(i, j, term.Q(r, s));
                }
            }
        }
        costs_.push_back(std::move(term));
    }
    for (const auto &binding : prog.getAllCosts()) {
        const Cost *cost = binding.evaluator().get();
        if (dynamic_cast<const LinearCost *>(cost) == nullptr && dynamic_cast<const QuadraticCost *>(cost) == nullptr) {
            add_generic_cost(binding.evaluator(), indicesOf(prog, binding.variables()));
        }
    }
}

std::vector<int> ProgramModel::indicesOf(const MathematicalProgram &prog, const VectorXDecisionVariable &vars) const {
    std::vector<int> indices(static_cast<size_t>(vars.size()));
    for (Eigen::Index i = 0; i < vars.size(); ++i) {
        indices[static_cast<size_t>(i)] = prog.findDecisionVariableIndex(vars(i));
    }
    return indices;
}

void ProgramModel::addRows(const MathematicalProgram &prog, const std::shared_ptr<Constraint> &evaluator,
                           const VectorXDecisionVariable &vars, bool linear) {
    RowBlock block{evaluator, indicesOf(prog, vars), num_rows_};
    const int count = evaluator->num_constraints();
    if (!linear) {
        block.element = static_cast<int>(elements_.size());
        elements_.push_back({Element::Kind::Constraint, block.vars, num_rows_, count});
        element_evaluators_.push_back(evaluator);
    }
    row_lower_.conservativeResize(num_rows_ + count);
    row_upper_.conservativeResize(num_rows_ + count);
    row_lower_.segment(num_rows_, count) = evaluator->lower_bound();
    row_upper_.segment(num_rows_, count) = evaluator->upper_bound();
    num_rows_ += count;
    rows_.push_back(std::move(block));
}

bool ProgramModel::boundsConsistent() const { return (lower_.array() <= upper_.array()).all(); }

ProgramModel::Linearization ProgramModel::linearize(const Eigen::VectorXd &x, bool with_derivatives) const {
    Linearization lin;
    lin.cost_gradient = Eigen::VectorXd::Zero(num_vars_);
    lin.row_values.resize(num_rows_);
    lin.element_derivatives.resize(elements_.size());

    for (const CostTerm &term : costs_) {
        const Eigen::VectorXd local = gather(x, term.vars);
        switch (term.kind) {
        case CostTerm::Kind::Linear:
        case CostTerm::Kind::ConvexQuadratic: {
            Eigen::VectorXd gradient = term.b;
            lin.cost += term.b.dot(local) + term.c;
            if (term.kind == CostTerm::Kind::ConvexQuadratic) {
                const Eigen::VectorXd Qx = term.Q * local;
                lin.cost += 0.5 * local.dot(Qx);
                gradient += Qx;
            }
            for (size_t i = 0; i < term.vars.size(); ++i) {
                lin.cost_gradient(term.vars[i]) += gradient(static_cast<Eigen::Index>(i));
            }
            break;
        }
        case CostTerm::Kind::Generic: {
            if (!with_derivatives) {
                Eigen::VectorXd y(1);
                term.evaluator->eval(local, &y);
                lin.cost += y(0);
                break;
            }
            AutoDiffVecXd y;
            term.evaluator->eval(seed(x, term.vars), &y);
            lin.cost += y(0).value();
            Eigen::MatrixXd gradient = localJacobian(y, static_cast<Eigen::Index>(term.vars.size()));
            for (size_t i = 0; i < term.vars.size(); ++i) {
                lin.cost_gradient(term.vars[i]) += gradient(0, static_cast<Eigen::Index>(i));
            }
            lin.element_derivatives[static_cast<size_t>(term.element)] = std::move(gradient);
            break;
        }
        }
    }

    for (const RowBlock &block : rows_) {
        const int count = block.evaluator->num_constraints();
        if (!with_derivatives) {
            // Sized up front: some evaluators write rows without resizing.
            Eigen::VectorXd y(count);
            block.evaluator->eval(gather(x, block.vars), &y);
            lin.row_values.segment(block.first_row, count) = y;
            continue;
        }
        AutoDiffVecXd y;
        block.evaluator->eval(seed(x, block.vars), &y);
        Eigen::MatrixXd jacobian = localJacobian(y, static_cast<Eigen::Index>(block.vars.size()));
        for (int r = 0; r < count; ++r) {
            lin.row_values(block.first_row + r) = y(r).value();
            for (size_t i = 0; i < block.vars.size(); ++i) {
                // Explicit zeros are kept so the sparsity pattern does not depend on the iterate.
                lin.jacobian.emplace_back(block.first_row + r, block.vars[i],
                                          jacobian(r, static_cast<Eigen::Index>(i)));
            }
        }
        if (block.element >= 0) {
            lin.element_derivatives[static_cast<size_t>(block.element)] = std::move(jacobian);
        }
    }
    return lin;
}

Eigen::MatrixXd ProgramModel::elementDerivative(size_t e, const Eigen::VectorXd &local) const {
    const auto k = local.size();
    AutoDiffVecXd seeded(k);
    for (Eigen::Index i = 0; i < k; ++i) {
        seeded(i).value() = local(i);
        seeded(i).derivatives() = Eigen::VectorXd::Unit(k, i);
    }
    AutoDiffVecXd y;
    element_evaluators_[e]->eval(seeded, &y);
    return localJacobian(y, k);
}

Eigen::MatrixXd ProgramModel::elementHessian(size_t e, const Eigen::VectorXd &x, const Eigen::VectorXd &y) const {
    const Element &element = elements_[e];
    const Eigen::VectorXd local = gather(x, element.vars);
    const auto k = local.size();
    auto gradient = [&](const Eigen::VectorXd &at) -> Eigen::VectorXd {
        const Eigen::MatrixXd derivative = elementDerivative(e, at);
        if (element.kind == Element::Kind::Cost) {
            return derivative.row(0).transpose();
        }
        return derivative.transpose() * y.segment(element.first_row, element.num_rows);
    };
    Eigen::MatrixXd H(k, k);
    for (Eigen::Index j = 0; j < k; ++j) {
        const double h = kHessianDifferenceStep * std::max(1.0, std::abs(local(j)));
        Eigen::VectorXd plus = local;
        Eigen::VectorXd minus = local;
        plus(j) += h;
        minus(j) -= h;
        H.col(j) = (gradient(plus) - gradient(minus)) / (2.0 * h);
    }
    return 0.5 * (H + H.transpose());
}

double ProgramModel::cost(const Eigen::VectorXd &x) const { return linearize(x, false).cost; }

Eigen::VectorXd ProgramModel::rowValues(const Eigen::VectorXd &x) const { return linearize(x, false).row_values; }

double ProgramModel::rowViolation(const Eigen::VectorXd &row_values) const {
    return ((row_lower_ - row_values).cwiseMax(0.0) + (row_values - row_upper_).cwiseMax(0.0)).sum();
}

Eigen::VectorXd ProgramModel::clampToBounds(const Eigen::VectorXd &x) const {
    return x.cwiseMax(lower_).cwiseMin(upper_);
}

Eigen::SparseMatrix<double> ProgramModel::convexQuadraticHessian() const {
    Eigen::SparseMatrix<double> H(num_vars_, num_vars_);
    H.setFromTriplets(quadratic_hessian_.begin(), quadratic_hessian_.end());
    return H;
}

void ProgramModel::assembleRows(const Eigen::VectorXd &x, const Linearization &lin, Eigen::SparseMatrix<double> *A,
                                Eigen::VectorXd *l, Eigen::VectorXd *u) const {
    const auto num_bounded = static_cast<int>(bounded_vars_.size());
    std::vector<Eigen::Triplet<double>> triplets = lin.jacobian;
    l->resize(num_rows_ + num_bounded);
    u->resize(num_rows_ + num_bounded);
    l->head(num_rows_) = row_lower_ - lin.row_values;
    u->head(num_rows_) = row_upper_ - lin.row_values;
    for (int k = 0; k < num_bounded; ++k) {
        const int var = bounded_vars_[static_cast<size_t>(k)];
        triplets.emplace_back(num_rows_ + k, var, 1.0);
        (*l)(num_rows_ + k) = lower_(var) - x(var);
        (*u)(num_rows_ + k) = upper_(var) - x(var);
    }
    A->resize(num_rows_ + num_bounded, num_vars_);
    A->setFromTriplets(triplets.begin(), triplets.end());
}

} // namespace vernon::internal

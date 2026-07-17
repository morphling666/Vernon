//
// Created by teh on 10/28/2024.
//
#include "mathematical_program.h"
#include "math/solvers/create_constraint.h"
#include "utils/format.hpp"

#include <cstddef>
#include <limits>
#include <memory>
#include <ostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vernon {

const double kInf = std::numeric_limits<double>::infinity();

MathematicalProgram::MathematicalProgram() = default;

MathematicalProgram::~MathematicalProgram() = default;

template <typename T> VectorX<T> Flatten(const Eigen::Ref<const MatrixX<T>> &mat) {
    if (mat.cols() == 1) {
        return mat;
    } else {
        VectorX<T> vec(mat.size());
        for (int j = 0; j < mat.cols(); ++j) {
            vec.segment(j * mat.rows(), mat.rows()) = mat.col(j);
        }
        return vec;
    }
}

int MathematicalProgram::findDecisionVariableIndex(const DecisionVariable &var) const {
    auto it = decision_variable_index_.find(var.getId());
    if (it == decision_variable_index_.end()) {
        VERNON_PANIC("{} is not a decision variable in the mathematical program, "
                     "when calling FindDecisionVariableIndex.\n",
                     var);
    }
    return it->second;
}

void MathematicalProgram::checkIsDecisionVariable(const VectorXDecisionVariable &vars) const {
    for (int i = 0; i < vars.rows(); ++i) {
        for (int j = 0; j < vars.cols(); ++j) {
            if (decision_variable_index_.find(vars(i, j).getId()) == decision_variable_index_.end()) {
                VERNON_PANIC("{} is not a decision variable of the mathematical program.", vars(i, j));
            }
        }
    }
}

template <typename C> bool MathematicalProgram::checkBinding(const Binding<C> &binding) const {
    checkIsDecisionVariable(binding.variables());
    return (binding.evaluator()->num_outputs() > 0);
}

Binding<Constraint> MathematicalProgram::addConstraint(const Binding<Constraint> &binding) {
    // TODO: support more kinds of constraint.
    // Move kGenericConstraint, etc. to Constraint. Dispatch based on this
    // information. As it is, this causes extra work when we explicitly want a
    // generic constraint.

    // If we get here, then this was possibly a dynamically-simplified
    // constraint. Determine correct container. As last resort, add to generic
    // constraints.
    Constraint *constraint = binding.evaluator().get();
    if (!constraint->supportHessian()) {
        support_full_newton_ = false;
        support_guass_newton_ = false;
    }
    // Check constraints types in reverse order, such that classes that inherit
    // from other classes will not be prematurely added to less specific (or
    // incorrect) container.
    // if (dynamic_cast<LinearMatrixInequalityConstraint*>(constraint)) {
    //    return addConstraint(BindingDynamicCast<LinearMatrixInequalityConstraint>(
    //                    binding));
    //} else if (dynamic_cast<PositiveSemidefiniteConstraint*>(constraint)) {
    //    return addConstraint(BindingDynamicCast<PositiveSemidefiniteConstraint>(binding));
    //} else if (dynamic_cast<RotatedLorentzConeConstraint*>(constraint)) {
    //    return addConstraint(BindingDynamicCast<RotatedLorentzConeConstraint>(binding));
    //} else if (dynamic_cast<LorentzConeConstraint*>(constraint)) {
    //    return addConstraint(BindingDynamicCast<LorentzConeConstraint>(binding));
    //} else if (dynamic_cast<QuadraticConstraint*>(constraint)) {
    //    return addConstraint(BindingDynamicCast<QuadraticConstraint>(binding));
    if (dynamic_cast<LinearConstraint *>(constraint)) {
        return addConstraint(bindingDynamicCast<LinearConstraint>(binding));
    } else {
        if (!checkBinding(binding)) {
            return binding;
        }
        required_capabilities_.insert(ProgramAttribute::GenericConstraint);
        generic_constraints_.push_back(binding);
        return generic_constraints_.back();
    }
}

Binding<Constraint> MathematicalProgram::addConstraint(const symbolic::Expression &e, const double lb,
                                                       const double ub) {
    return addConstraint(parseConstraint(e, lb, ub));
}

Binding<Constraint> MathematicalProgram::addConstraint(const Eigen::Ref<const MatrixX<symbolic::Expression>> &v,
                                                       const Eigen::Ref<const Eigen::MatrixXd> &lb,
                                                       const Eigen::Ref<const Eigen::MatrixXd> &ub) {
    assert(v.rows() == lb.rows());
    assert(v.rows() == ub.rows());
    assert(v.cols() == lb.cols());
    assert(v.cols() == ub.cols());
    return addConstraint(parseConstraint(Flatten(v), Flatten(lb), Flatten(ub)));
}

// Binding<Constraint> MathematicalProgram::addConstraint(const Formula& f) {
//    return addConstraint(internal::ParseConstraint(f));
//}

Binding<BoundingBoxConstraint> MathematicalProgram::addConstraint(const Binding<BoundingBoxConstraint> &binding) {
    // if (!CheckBinding(binding)) {
    // return binding;
    //}
    assert(binding.evaluator()->num_outputs() == static_cast<int>(binding.getNumElements()));
    required_capabilities_.insert(ProgramAttribute::LinearConstraint);
    bbox_constraints_.push_back(binding);
    return bbox_constraints_.back();
}

Binding<BoundingBoxConstraint>
MathematicalProgram::addBoundingBoxConstraint(const Eigen::Ref<const Eigen::MatrixXd> &lb,
                                              const Eigen::Ref<const Eigen::MatrixXd> &ub,
                                              const Eigen::Ref<const MatrixXDecisionVariable> &vars) {
    assert(lb.rows() == ub.rows());
    assert(lb.rows() == vars.rows());
    assert(lb.cols() == ub.cols());
    assert(lb.cols() == vars.cols());
    auto constraint = std::make_shared<BoundingBoxConstraint>(Flatten(lb), Flatten(ub));
    return addConstraint(Binding<BoundingBoxConstraint>(constraint, Flatten(vars)));
}

Binding<LinearConstraint> MathematicalProgram::addConstraint(const Binding<LinearConstraint> &binding) {
    // Because the ParseConstraint methods can return instances of
    // LinearEqualityConstraint or BoundingBoxConstraint, do a dynamic check
    // here.
    LinearConstraint *constraint = binding.evaluator().get();
    if (dynamic_cast<BoundingBoxConstraint *>(constraint)) {
        return addConstraint(bindingDynamicCast<BoundingBoxConstraint>(binding));
    } else if (dynamic_cast<LinearEqualityConstraint *>(constraint)) {
        return addConstraint(bindingDynamicCast<LinearEqualityConstraint>(binding));
    } else {
        if (!checkBinding(binding)) {
            return binding;
        }
        required_capabilities_.insert(ProgramAttribute::LinearConstraint);
        linear_constraints_.push_back(binding);
        return linear_constraints_.back();
    }
}

Binding<LinearEqualityConstraint> MathematicalProgram::addConstraint(const Binding<LinearEqualityConstraint> &binding) {
    if (!checkBinding(binding)) {
        return binding;
    }
    required_capabilities_.insert(ProgramAttribute::LinearEqualityConstraint);
    linear_equality_constraints_.push_back(binding);
    return linear_equality_constraints_.back();
}

Binding<LinearEqualityConstraint>
MathematicalProgram::addLinearEqualityConstraint(const Eigen::Ref<const Eigen::MatrixXd> &Aeq,
                                                 const Eigen::Ref<const Eigen::VectorXd> &beq,
                                                 const Eigen::Ref<const VectorXDecisionVariable> &vars) {
    return addConstraint(std::make_shared<LinearEqualityConstraint>(Aeq, beq), vars);
}

Binding<Cost> MathematicalProgram::addCost(const Binding<Cost> &binding) {
    /// TODO: add more cost type here
    Cost *cost = binding.evaluator().get();
    if (dynamic_cast<QuadraticCost *>(cost)) {
        return addCost(bindingDynamicCast<QuadraticCost>(binding));
    } else if (dynamic_cast<LinearCost *>(cost)) {
        return addCost(bindingDynamicCast<LinearCost>(binding));
    } else if (dynamic_cast<L1NormCost *>(cost)) {
        return addCost(bindingDynamicCast<L1NormCost>(binding));
    } else if (dynamic_cast<L2NormCost *>(cost)) {
        return addCost(bindingDynamicCast<L2NormCost>(binding));
    } else {
        assert(checkBinding(binding));
        if (!cost->supportHessian()) {
            support_full_newton_ = false;
            support_guass_newton_ = false;
        }
        required_capabilities_.insert(ProgramAttribute::GenericCost);
        generic_costs_.push_back(binding);
        return generic_costs_.back();
    }
}

Binding<LinearCost> MathematicalProgram::addCost(const Binding<LinearCost> &binding) {
    assert(checkBinding(binding));
    required_capabilities_.insert(ProgramAttribute::LinearCost);
    linear_costs_.push_back(binding);
    return linear_costs_.back();
}

// Binding<LinearCost> MathematicalProgram::AddLinearCost(const Expression& e) {
//    return AddCost(internal::ParseLinearCost(e));
//}

Binding<LinearCost> MathematicalProgram::addLinearCost(const Eigen::Ref<const Eigen::VectorXd> &a, double b,
                                                       const Eigen::Ref<const VectorXDecisionVariable> &vars) {
    return addCost(std::make_shared<LinearCost>(a, b), vars);
}

Binding<QuadraticCost> MathematicalProgram::addCost(const Binding<QuadraticCost> &binding) {
    assert(checkBinding(binding));
    required_capabilities_.insert(ProgramAttribute::QuadraticCost);
    assert(binding.evaluator()->Q().rows() == static_cast<int>(binding.getNumElements()) &&
           binding.evaluator()->b().rows() == static_cast<int>(binding.getNumElements()));
    quadratic_costs_.push_back(binding);
    return quadratic_costs_.back();
}

// Binding<QuadraticCost> MathematicalProgram::AddQuadraticCost(
//        const Expression& e, std::optional<bool> is_convex) {
//    return AddCost(internal::ParseQuadraticCost(e, is_convex));
//}

Binding<QuadraticCost>
MathematicalProgram::addQuadraticErrorCost(const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                           const Eigen::Ref<const Eigen::VectorXd> &x_desired,
                                           const Eigen::Ref<const VectorXDecisionVariable> &vars) {
    return addCost(makeQuadraticErrorCost(Q, x_desired), vars);
}

Binding<QuadraticCost> MathematicalProgram::addQuadraticCost(const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                             const Eigen::Ref<const Eigen::VectorXd> &b, double c,
                                                             const Eigen::Ref<const VectorXDecisionVariable> &vars,
                                                             std::optional<bool> is_convex) {
    return addCost(std::make_shared<QuadraticCost>(Q, b, c, is_convex), vars);
}

Binding<QuadraticCost> MathematicalProgram::addQuadraticCost(const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                             const Eigen::Ref<const Eigen::VectorXd> &b,
                                                             const Eigen::Ref<const VectorXDecisionVariable> &vars,
                                                             std::optional<bool> is_convex) {
    return addQuadraticCost(Q, b, 0., vars, is_convex);
}

std::vector<Binding<Cost>> MathematicalProgram::getAllCosts() const {
    auto costlist = generic_costs_;
    costlist.insert(costlist.end(), linear_costs_.begin(), linear_costs_.end());
    costlist.insert(costlist.end(), quadratic_costs_.begin(), quadratic_costs_.end());
    // costlist.insert(costlist.end(), l2norm_costs_.begin(), l2norm_costs_.end());
    return costlist;
}

void MathematicalProgram::setInitialGuess(const Symbol &decision_variable, double variable_guess_value) {
    x_initial_guess_(findDecisionVariableIndex(decision_variable)) = variable_guess_value;
}

void MathematicalProgram::appendNanToEnd(int new_var_size, Eigen::VectorXd *v) {
    v->conservativeResize(v->rows() + new_var_size);
    v->tail(new_var_size).fill(std::numeric_limits<double>::quiet_NaN());
}

} // namespace vernon

//
// Created by teh on 10/28/2024.
//
#include "mathematical_program.h"
#include "math/solvers/create_constraint.h"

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

int MathematicalProgram::FindDecisionVariableIndex(const DecisionVariable &var) const {
    auto it = decision_variable_index_.find(var.get_id());
    if (it == decision_variable_index_.end()) {
        ostringstream oss;
        oss << var
            << " is not a decision variable in the mathematical program, "
               "when calling FindDecisionVariableIndex.\n";
        throw runtime_error(oss.str());
    }
    return it->second;
}

void MathematicalProgram::CheckIsDecisionVariable(const VectorXDecisionVariable &vars) const {
    for (int i = 0; i < vars.rows(); ++i) {
        for (int j = 0; j < vars.cols(); ++j) {
            if (decision_variable_index_.find(vars(i, j).get_id()) == decision_variable_index_.end()) {
                std::stringstream error_message;
                error_message << vars(i, j) << " is not a decision variable of the mathematical program.";
                throw std::logic_error(error_message.str());
            }
        }
    }
}

template <typename C> bool MathematicalProgram::CheckBinding(const Binding<C> &binding) const {
    CheckIsDecisionVariable(binding.variables());
    return (binding.evaluator()->num_outputs() > 0);
}

Binding<Constraint> MathematicalProgram::AddConstraint(const Binding<Constraint> &binding) {
    // TODO: support more kinds of constraint.
    // Move kGenericConstraint, etc. to Constraint. Dispatch based on this
    // information. As it is, this causes extra work when we explicitly want a
    // generic constraint.

    // If we get here, then this was possibly a dynamically-simplified
    // constraint. Determine correct container. As last resort, add to generic
    // constraints.
    Constraint *constraint = binding.evaluator().get();
    // Check constraints types in reverse order, such that classes that inherit
    // from other classes will not be prematurely added to less specific (or
    // incorrect) container.
    // if (dynamic_cast<LinearMatrixInequalityConstraint*>(constraint)) {
    //    return AddConstraint(BindingDynamicCast<LinearMatrixInequalityConstraint>(
    //                    binding));
    //} else if (dynamic_cast<PositiveSemidefiniteConstraint*>(constraint)) {
    //    return AddConstraint(BindingDynamicCast<PositiveSemidefiniteConstraint>(binding));
    //} else if (dynamic_cast<RotatedLorentzConeConstraint*>(constraint)) {
    //    return AddConstraint(BindingDynamicCast<RotatedLorentzConeConstraint>(binding));
    //} else if (dynamic_cast<LorentzConeConstraint*>(constraint)) {
    //    return AddConstraint(BindingDynamicCast<LorentzConeConstraint>(binding));
    //} else if (dynamic_cast<QuadraticConstraint*>(constraint)) {
    //    return AddConstraint(BindingDynamicCast<QuadraticConstraint>(binding));
    if (dynamic_cast<LinearConstraint *>(constraint)) {
        return AddConstraint(BindingDynamicCast<LinearConstraint>(binding));
    } else {
        if (!CheckBinding(binding)) {
            return binding;
        }
        required_capabilities_.insert(Vernon::ProgramAttribute::GenericConstraint);
        generic_constraints_.push_back(binding);
        return generic_constraints_.back();
    }
}

Binding<Constraint> MathematicalProgram::AddConstraint(const Vernon::Symbolic::Expression &e, const double lb,
                                                       const double ub) {
    return AddConstraint(ParseConstraint(e, lb, ub));
}

Binding<Constraint> MathematicalProgram::AddConstraint(const Eigen::Ref<const MatrixX<Vernon::Symbolic::Expression>> &v,
                                                       const Eigen::Ref<const Eigen::MatrixXd> &lb,
                                                       const Eigen::Ref<const Eigen::MatrixXd> &ub) {
    assert(v.rows() == lb.rows());
    assert(v.rows() == ub.rows());
    assert(v.cols() == lb.cols());
    assert(v.cols() == ub.cols());
    return AddConstraint(ParseConstraint(Flatten(v), Flatten(lb), Flatten(ub)));
}

// Binding<Constraint> MathematicalProgram::AddConstraint(const Formula& f) {
//    return AddConstraint(internal::ParseConstraint(f));
//}

Binding<BoundingBoxConstraint> MathematicalProgram::AddConstraint(const Binding<BoundingBoxConstraint> &binding) {
    // if (!CheckBinding(binding)) {
    // return binding;
    //}
    assert(binding.evaluator()->num_outputs() == static_cast<int>(binding.GetNumElements()));
    required_capabilities_.insert(Vernon::ProgramAttribute::LinearConstraint);
    bbox_constraints_.push_back(binding);
    return bbox_constraints_.back();
}

Binding<BoundingBoxConstraint>
MathematicalProgram::AddBoundingBoxConstraint(const Eigen::Ref<const Eigen::MatrixXd> &lb,
                                              const Eigen::Ref<const Eigen::MatrixXd> &ub,
                                              const Eigen::Ref<const MatrixXDecisionVariable> &vars) {
    assert(lb.rows() == ub.rows());
    assert(lb.rows() == vars.rows());
    assert(lb.cols() == ub.cols());
    assert(lb.cols() == vars.cols());
    shared_ptr<BoundingBoxConstraint> constraint = make_shared<BoundingBoxConstraint>(Flatten(lb), Flatten(ub));
    return AddConstraint(Binding<BoundingBoxConstraint>(constraint, Flatten(vars)));
}

Binding<LinearConstraint> MathematicalProgram::AddConstraint(const Binding<LinearConstraint> &binding) {
    // Because the ParseConstraint methods can return instances of
    // LinearEqualityConstraint or BoundingBoxConstraint, do a dynamic check
    // here.
    LinearConstraint *constraint = binding.evaluator().get();
    if (dynamic_cast<BoundingBoxConstraint *>(constraint)) {
        return AddConstraint(BindingDynamicCast<BoundingBoxConstraint>(binding));
    } else if (dynamic_cast<LinearEqualityConstraint *>(constraint)) {
        return AddConstraint(BindingDynamicCast<LinearEqualityConstraint>(binding));
    } else {
        if (!CheckBinding(binding)) {
            return binding;
        }
        required_capabilities_.insert(Vernon::ProgramAttribute::LinearConstraint);
        linear_constraints_.push_back(binding);
        return linear_constraints_.back();
    }
}

Binding<LinearEqualityConstraint> MathematicalProgram::AddConstraint(const Binding<LinearEqualityConstraint> &binding) {
    if (!CheckBinding(binding)) {
        return binding;
    }
    required_capabilities_.insert(Vernon::ProgramAttribute::LinearEqualityConstraint);
    linear_equality_constraints_.push_back(binding);
    return linear_equality_constraints_.back();
}

Binding<LinearEqualityConstraint>
MathematicalProgram::AddLinearEqualityConstraint(const Eigen::Ref<const Eigen::MatrixXd> &Aeq,
                                                 const Eigen::Ref<const Eigen::VectorXd> &beq,
                                                 const Eigen::Ref<const VectorXDecisionVariable> &vars) {
    return AddConstraint(make_shared<LinearEqualityConstraint>(Aeq, beq), vars);
}

Binding<Cost> MathematicalProgram::AddCost(const Binding<Cost> &binding) {
    // See AddConstraint(const Binding<Constraint>&) for explanation
    Cost *cost = binding.evaluator().get();
    if (dynamic_cast<QuadraticCost *>(cost)) {
        return AddCost(BindingDynamicCast<QuadraticCost>(binding));
    } else if (dynamic_cast<LinearCost *>(cost)) {
        return AddCost(BindingDynamicCast<LinearCost>(binding));
        //} else if (dynamic_cast<L2NormCost*>(cost)) {
        //    return AddCost(BindingDynamicCast<L2NormCost>(binding));
    } else {
        assert(CheckBinding(binding));
        required_capabilities_.insert(Vernon::ProgramAttribute::GenericCost);
        generic_costs_.push_back(binding);
        return generic_costs_.back();
    }
}

Binding<LinearCost> MathematicalProgram::AddCost(const Binding<LinearCost> &binding) {
    assert(CheckBinding(binding));
    required_capabilities_.insert(Vernon::ProgramAttribute::LinearCost);
    linear_costs_.push_back(binding);
    return linear_costs_.back();
}

// Binding<LinearCost> MathematicalProgram::AddLinearCost(const Expression& e) {
//    return AddCost(internal::ParseLinearCost(e));
//}

Binding<LinearCost> MathematicalProgram::AddLinearCost(const Eigen::Ref<const Eigen::VectorXd> &a, double b,
                                                       const Eigen::Ref<const VectorXDecisionVariable> &vars) {
    return AddCost(make_shared<LinearCost>(a, b), vars);
}

Binding<QuadraticCost> MathematicalProgram::AddCost(const Binding<QuadraticCost> &binding) {
    assert(CheckBinding(binding));
    required_capabilities_.insert(Vernon::ProgramAttribute::QuadraticCost);
    assert(binding.evaluator()->Q().rows() == static_cast<int>(binding.GetNumElements()) &&
           binding.evaluator()->b().rows() == static_cast<int>(binding.GetNumElements()));
    quadratic_costs_.push_back(binding);
    return quadratic_costs_.back();
}

// Binding<QuadraticCost> MathematicalProgram::AddQuadraticCost(
//        const Expression& e, std::optional<bool> is_convex) {
//    return AddCost(internal::ParseQuadraticCost(e, is_convex));
//}

Binding<QuadraticCost>
MathematicalProgram::AddQuadraticErrorCost(const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                           const Eigen::Ref<const Eigen::VectorXd> &x_desired,
                                           const Eigen::Ref<const VectorXDecisionVariable> &vars) {
    return AddCost(MakeQuadraticErrorCost(Q, x_desired), vars);
}

Binding<QuadraticCost> MathematicalProgram::AddQuadraticCost(const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                             const Eigen::Ref<const Eigen::VectorXd> &b, double c,
                                                             const Eigen::Ref<const VectorXDecisionVariable> &vars,
                                                             std::optional<bool> is_convex) {
    return AddCost(make_shared<QuadraticCost>(Q, b, c, is_convex), vars);
}

Binding<QuadraticCost> MathematicalProgram::AddQuadraticCost(const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                             const Eigen::Ref<const Eigen::VectorXd> &b,
                                                             const Eigen::Ref<const VectorXDecisionVariable> &vars,
                                                             std::optional<bool> is_convex) {
    return AddQuadraticCost(Q, b, 0., vars, is_convex);
}

std::vector<Binding<Cost>> MathematicalProgram::GetAllCosts() const {
    auto costlist = generic_costs_;
    costlist.insert(costlist.end(), linear_costs_.begin(), linear_costs_.end());
    costlist.insert(costlist.end(), quadratic_costs_.begin(), quadratic_costs_.end());
    // costlist.insert(costlist.end(), l2norm_costs_.begin(), l2norm_costs_.end());
    return costlist;
}

void MathematicalProgram::SetInitialGuess(const Symbol &decision_variable, double variable_guess_value) {
    x_initial_guess_(FindDecisionVariableIndex(decision_variable)) = variable_guess_value;
}

void MathematicalProgram::AppendNanToEnd(int new_var_size, Eigen::VectorXd *v) {
    v->conservativeResize(v->rows() + new_var_size);
    v->tail(new_var_size).fill(std::numeric_limits<double>::quiet_NaN());
}

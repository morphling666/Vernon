#include "mathematical_program.h"

#include <limits>
#include <memory>
#include <vector>

#include "utils/format.hpp"

namespace vernon {

MathematicalProgram::MathematicalProgram() = default;

MathematicalProgram::~MathematicalProgram() = default;

namespace {

/// Column-major flattening, matching the order in which newContinuousVariables lays out matrix variables.
template <typename T> Eigen::VectorX<T> flatten(const Eigen::Ref<const Eigen::MatrixX<T>> &mat) {
    return mat.reshaped();
}

} // namespace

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
    // Linear constraints bound as generic ones are routed to the typed containers so solvers see their structure.
    if (dynamic_cast<LinearConstraint *>(binding.evaluator().get()) != nullptr) {
        return addConstraint(bindingDynamicCast<LinearConstraint>(binding));
    }
    if (!checkBinding(binding)) {
        return binding;
    }
    generic_constraints_.push_back(binding);
    return generic_constraints_.back();
}

Binding<BoundingBoxConstraint> MathematicalProgram::addConstraint(const Binding<BoundingBoxConstraint> &binding) {
    assert(binding.evaluator()->num_outputs() == static_cast<int>(binding.getNumElements()));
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
    auto constraint = std::make_shared<BoundingBoxConstraint>(flatten<double>(lb), flatten<double>(ub));
    return addConstraint(Binding<BoundingBoxConstraint>(constraint, flatten<DecisionVariable>(vars)));
}

Binding<LinearConstraint> MathematicalProgram::addConstraint(const Binding<LinearConstraint> &binding) {
    LinearConstraint *constraint = binding.evaluator().get();
    if (dynamic_cast<BoundingBoxConstraint *>(constraint)) {
        return addConstraint(bindingDynamicCast<BoundingBoxConstraint>(binding));
    } else if (dynamic_cast<LinearEqualityConstraint *>(constraint)) {
        return addConstraint(bindingDynamicCast<LinearEqualityConstraint>(binding));
    } else {
        if (!checkBinding(binding)) {
            return binding;
        }
        linear_constraints_.push_back(binding);
        return linear_constraints_.back();
    }
}

Binding<LinearEqualityConstraint> MathematicalProgram::addConstraint(const Binding<LinearEqualityConstraint> &binding) {
    if (!checkBinding(binding)) {
        return binding;
    }
    linear_equality_constraints_.push_back(binding);
    return linear_equality_constraints_.back();
}

Binding<LinearEqualityConstraint>
MathematicalProgram::addLinearEqualityConstraint(const Eigen::Ref<const Eigen::MatrixXd> &Aeq,
                                                 const Eigen::Ref<const Eigen::VectorXd> &beq,
                                                 const Eigen::Ref<const VectorXDecisionVariable> &vars) {
    return addConstraint(std::make_shared<LinearEqualityConstraint>(Aeq, beq), vars);
}

Binding<LinearConstraint> MathematicalProgram::addLinearConstraint(
    const Eigen::Ref<const Eigen::MatrixXd> &A, const Eigen::Ref<const Eigen::VectorXd> &lb,
    const Eigen::Ref<const Eigen::VectorXd> &ub, const Eigen::Ref<const VectorXDecisionVariable> &vars) {
    return addConstraint(std::make_shared<LinearConstraint>(A, lb, ub), vars);
}

Binding<Cost> MathematicalProgram::addCost(const Binding<Cost> &binding) {
    // Only types with their own container are dispatched; anything else (including L1/L2 norm costs) is generic.
    Cost *cost = binding.evaluator().get();
    if (dynamic_cast<QuadraticCost *>(cost) != nullptr) {
        return addCost(bindingDynamicCast<QuadraticCost>(binding));
    }
    if (dynamic_cast<LinearCost *>(cost) != nullptr) {
        return addCost(bindingDynamicCast<LinearCost>(binding));
    }
    assert(checkBinding(binding));
    generic_costs_.push_back(binding);
    return generic_costs_.back();
}

Binding<LinearCost> MathematicalProgram::addCost(const Binding<LinearCost> &binding) {
    assert(checkBinding(binding));
    linear_costs_.push_back(binding);
    return linear_costs_.back();
}

Binding<LinearCost> MathematicalProgram::addLinearCost(const Eigen::Ref<const Eigen::VectorXd> &a, double b,
                                                       const Eigen::Ref<const VectorXDecisionVariable> &vars) {
    return addCost(std::make_shared<LinearCost>(a, b), vars);
}

Binding<QuadraticCost> MathematicalProgram::addCost(const Binding<QuadraticCost> &binding) {
    assert(checkBinding(binding));
    assert(binding.evaluator()->Q().rows() == static_cast<int>(binding.getNumElements()) &&
           binding.evaluator()->b().rows() == static_cast<int>(binding.getNumElements()));
    quadratic_costs_.push_back(binding);
    return quadratic_costs_.back();
}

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
    return costlist;
}

void MathematicalProgram::setInitialGuess(const DecisionVariable &decision_variable, double variable_guess_value) {
    x_initial_guess_(findDecisionVariableIndex(decision_variable)) = variable_guess_value;
}

void MathematicalProgram::appendNanToEnd(int new_var_size, Eigen::VectorXd *v) {
    v->conservativeResize(v->rows() + new_var_size);
    v->tail(new_var_size).fill(std::numeric_limits<double>::quiet_NaN());
}

} // namespace vernon

#include "mathematical_program_result.h"

#include <cmath>

#include "utils/format.hpp"

namespace vernon {

std::string to_string(SolutionResult solution_result) {
    switch (solution_result) {
    case SolutionResult::SolutionFound:
        return "SolutionFound";
    case SolutionResult::InvalidInput:
        return "InvalidInput";
    case SolutionResult::InfeasibleConstraints:
        return "InfeasibleConstraints";
    case SolutionResult::Unbounded:
        return "Unbounded";
    case SolutionResult::InfeasibleOrUnbounded:
        return "InfeasibleOrUnbounded";
    case SolutionResult::IterationLimit:
        return "IterationLimit";
    case SolutionResult::SolverSpecificError:
        return "SolverSpecificError";
    case SolutionResult::DualInfeasible:
        return "DualInfeasible";
    case SolutionResult::SolutionResultNotSet:
        return "SolutionResultNotSet";
    }
    return "Unknown";
}

std::ostream &operator<<(std::ostream &os, SolutionResult solution_result) { return os << to_string(solution_result); }

namespace {

const SolverId &unknownSolverId() {
    static const SolverId id("unknown");
    return id;
}

} // namespace

MathematicalProgramResult::MathematicalProgramResult()
    : solution_result_{SolutionResult::SolutionResultNotSet}, x_val_{0}, optimal_cost_{NAN},
      solver_id_{unknownSolverId()} {}

bool MathematicalProgramResult::is_success() const { return solution_result_ == SolutionResult::SolutionFound; }

void MathematicalProgramResult::set_x_val(const Eigen::VectorXd &x_val) {
    VERNON_EXPECT(decision_variable_index_.has_value(), "set_x_val requires set_decision_variable_index first.");
    VERNON_EXPECT(x_val.size() == static_cast<Eigen::Index>(decision_variable_index_->size()),
                  "set_x_val expects {} values, got {}.", decision_variable_index_->size(), x_val.size());
    x_val_ = x_val;
}

double getVariableValue(const DecisionVariable &var,
                        const std::optional<std::unordered_map<DecisionVariable::Id, int>> &variable_index,
                        const Eigen::Ref<const Eigen::VectorXd> &variable_values) {
    VERNON_EXPECT(variable_index.has_value(), "getVariableValue: no variable index.");
    assert(variable_values.rows() == static_cast<Eigen::Index>(variable_index->size()));
    auto it = variable_index->find(var.getId());
    VERNON_EXPECT(it != variable_index->end(), "getVariableValue: {} is not a variable of the program.", var.name());
    return variable_values(it->second);
}

double MathematicalProgramResult::getSolution(const DecisionVariable &var) const {
    return getVariableValue(var, decision_variable_index_, x_val_);
}

} // namespace vernon

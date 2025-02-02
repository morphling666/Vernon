//
// Created by teh on 11/17/2024.
//
#include "mathematical_program_result.h"

std::string to_string(SolutionResult solution_result) {
    switch (solution_result) {
    case SolutionResult::kSolutionFound:
        return "SolutionFound";
    case SolutionResult::kInvalidInput:
        return "InvalidInput";
    case SolutionResult::kInfeasibleConstraints:
        return "InfeasibleConstraints";
    case SolutionResult::kUnbounded:
        return "Unbounded";
    case SolutionResult::kInfeasibleOrUnbounded:
        return "InfeasibleOrUnbounded";
    case SolutionResult::kIterationLimit:
        return "IterationLimit";
    case SolutionResult::kSolverSpecificError:
        return "SolverSpecificError";
    case SolutionResult::kDualInfeasible:
        return "DualInfeasible";
    case SolutionResult::kSolutionResultNotSet:
        return "SolutionResultNotSet";
    }
    // The following lines should not be reached, we add this line due to a defect
    // in the compiler.
    throw std::runtime_error("Should not reach here");
}

SolverId UnknownId() {
    static SolverId result(SolverId({}));
    return result;
}

// MathematicalProgramResult::MathematicalProgramResult()
//        : decision_variable_index_{},
//          solution_result_{SolutionResult::kSolutionResultNotSet},
//          x_val_{0},
//          optimal_cost_{NAN},
//          solver_id_{UnknownId()},
//          solver_details_{nullptr} {}

MathematicalProgramResult::MathematicalProgramResult()
    : decision_variable_index_{}, solution_result_{SolutionResult::kSolutionResultNotSet}, x_val_{0},
      optimal_cost_{NAN}, solver_id_{UnknownId()} {}

bool MathematicalProgramResult::is_success() const { return solution_result_ == SolutionResult::kSolutionFound; }

void MathematicalProgramResult::set_x_val(const Eigen::VectorXd &x_val) {
    // DRAKE_DEMAND(decision_variable_index_.has_value());
    if (x_val.size() != static_cast<int>(decision_variable_index_->size())) {
        std::stringstream oss;
        oss << "MathematicalProgramResult::set_x_val, the dimension of x_val is " << x_val.size() << ", expected "
            << decision_variable_index_->size();
        throw std::invalid_argument(oss.str());
    }
    x_val_ = x_val;
}

double GetVariableValue(const Symbol &var, const std::optional<std::unordered_map<Symbol::Id, int>> &variable_index,
                        const Eigen::Ref<const Eigen::VectorXd> &variable_values) {
    assert(variable_index.has_value());
    assert(variable_values.rows() == static_cast<int>(variable_index->size()));
    auto it = variable_index->find(var.get_id());
    if (it == variable_index->end()) {
        std::ostringstream error_message;
        error_message << "GetVariableValue: " << var.get_name() << " is not captured by the variable_index map.";
        throw std::invalid_argument(error_message.str());
    }
    return variable_values(it->second);
}

double MathematicalProgramResult::GetSolution(const Symbol &var) const {
    return GetVariableValue(var, decision_variable_index_, x_val_);
}

std::ostream &operator<<(std::ostream &os, SolutionResult solution_result) {
    os << to_string(solution_result);
    return os;
}
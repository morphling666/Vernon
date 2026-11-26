#ifndef VERNON_MATHEMATICAL_PROGRAM_RESULT_H
#define VERNON_MATHEMATICAL_PROGRAM_RESULT_H

#pragma once

#include <limits>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>

#include "math/solvers/binding.h"
#include "math/solvers/constraint.h"
#include "math/solvers/solver_id.h"
#include "mathematical_program.h"

namespace vernon {

enum SolutionResult {
    /** Found the optimal solution. */
    SolutionFound = 0,
    /** Invalid input. */
    InvalidInput = -1,
    /** The primal is infeasible. */
    InfeasibleConstraints = -2,
    /** The primal is unbounded. */
    Unbounded = -3,
    /** Solver-specific error. (Try enabling verbose solver output.) */
    SolverSpecificError = -4,
    /** The primal is either infeasible or unbounded. */
    InfeasibleOrUnbounded = -5,
    /** Reaches the iteration limits. */
    IterationLimit = -6,
    /** Dual problem is infeasible. In this case we cannot infer the status of the
    primal problem. */
    DualInfeasible = -7,
    /** The initial (invalid) solution result. This value should be overwritten by
    the solver during Solve(). */
    SolutionResultNotSet = -8
};

std::string to_string(SolutionResult solution_result);
std::ostream &operator<<(std::ostream &os, SolutionResult solution_result);

/**
 * Retrieve the value of a single variable @p var from @p variable_values.
 * @param var The variable whose value is going to be retrieved. @p var.get_id()
 * must be a key in @p variable_index.
 * @param variable_index maps the variable ID to its index in @p
 * variable_values.
 * @param variable_values The values of all variables.
 * @return variable_values(variable_index[var.get_id()]) if
 * var.get_id() is a valid key of @p variable_index.
 * Panics if var.get_id() is not a valid key of @p variable_index.
 * @pre All the mapped value in variable_index is in the range [0,
 * variable_values.rows())
 */
double getVariableValue(const DecisionVariable &var,
                        const std::optional<std::unordered_map<DecisionVariable::Id, int>> &variable_index,
                        const Eigen::Ref<const Eigen::VectorXd> &variable_values);

/**
 * The result returned by MathematicalProgram::Solve(). It stores the
 * solvers::SolutionResult (whether the program is solved to optimality,
 * detected infeasibility, etc), the optimal value for the decision variables,
 * the optimal cost, and solver specific details.
 */
class MathematicalProgramResult final {
public:
    /**
     * Constructs the result.
     */
    MathematicalProgramResult();

    /** Returns true if the optimization problem is solved successfully; false
     * otherwise.
     * get_solution_result() tells why a solve failed.
     */
    [[nodiscard]] bool is_success() const;

    /**
     * Sets decision_variable_index mapping, that maps each decision variable to
     * its index in the aggregated vector containing all decision variables in
     * MathematicalProgram. Initialize x_val to NAN.
     */
    void set_decision_variable_index(std::unordered_map<DecisionVariable::Id, int> decision_variable_index) {
        decision_variable_index_ = std::move(decision_variable_index);
        x_val_ = Eigen::VectorXd::Constant(decision_variable_index_->size(), std::numeric_limits<double>::quiet_NaN());
    }

    /** Gets decision_variable_index. */
    const std::optional<std::unordered_map<DecisionVariable::Id, int>> &get_decision_variable_index() const {
        return decision_variable_index_;
    }

    /** Sets SolutionResult. */
    void set_solution_result(SolutionResult solution_result) { solution_result_ = solution_result; }

    [[nodiscard]] SolutionResult get_solution_result() const { return solution_result_; }

    [[nodiscard]] double get_optimal_cost() const { return optimal_cost_; }

    /** Gets the decision variable values. */
    const Eigen::VectorXd &get_x_val() const { return x_val_; }

    /** Sets the decision variable values. */
    void set_x_val(const Eigen::VectorXd &x_val);

    /** Sets the optimal cost. */
    void set_optimal_cost(double optimal_cost) { optimal_cost_ = optimal_cost; }

    /** Sets the solver ID. */
    void set_solver_id(const SolverId &solver_id) { solver_id_ = solver_id; }

    /**
     * Evaluate a Binding at the solution.
     * @param binding A binding between a constraint/cost and the variables.
     * @pre The binding.variables() must be the within the decision variables in
     * the MathematicalProgram that generated this %MathematicalProgramResult.
     * @pre The user must have called set_decision_variable_index() function.
     */
    template <typename Evaluator> Eigen::VectorXd evalBinding(const Binding<Evaluator> &binding) const {
        assert(decision_variable_index_.has_value());
        Eigen::VectorXd binding_x(binding.getNumElements());
        for (int i = 0; i < binding_x.rows(); ++i) {
            binding_x(i) = x_val_(decision_variable_index_->at(binding.variables()(i).getId()));
        }
        Eigen::VectorXd binding_y(binding.evaluator()->num_outputs());
        binding.evaluator()->eval(binding_x, &binding_y);
        return binding_y;
    }

    /**
     * Gets the solution of all decision variables.
     */
    [[nodiscard]] const Eigen::VectorXd &getSolution() const { return x_val_; }

    /**
     * Gets the solution of a single decision variable.
     * @param var The decision variable.
     * @return The value of the decision variable after solving the problem.
     * Panics if `var` is not captured in the mapping set by set_decision_variable_index().
     */
    [[nodiscard]] double getSolution(const DecisionVariable &var) const;

    Eigen::MatrixXd getSolution(const Eigen::Ref<const MatrixXDecisionVariable> &m) const {
        Eigen::MatrixXd value(m.rows(), m.cols());
        for (int i = 0; i < m.rows(); ++i) {
            for (int j = 0; j < m.cols(); ++j) {
                value(i, j) = getSolution(m(i, j));
            }
        }
        return value;
    }

private:
    std::optional<std::unordered_map<DecisionVariable::Id, int>> decision_variable_index_{};
    SolutionResult solution_result_{};
    Eigen::VectorXd x_val_;
    double optimal_cost_{};
    SolverId solver_id_;
};

} // namespace vernon

#endif // VERNON_MATHEMATICAL_PROGRAM_RESULT_H

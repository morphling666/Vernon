//
// Created by teh on 10/28/2024.
//

#ifndef VERNON_MATHEMATICAL_PROGRAM_H
#define VERNON_MATHEMATICAL_PROGRAM_H

#include <Eigen/Eigen>

#include "math/decision_variable.h"
#include "math/solvers/binding.h"
#include "math/solvers/constraint.h"
#include "math/solvers/cost.h"
#include "math/solvers/program_attribute.h"
#include "math/solvers/solver_options.h"
#include "math/symbolic/expression.h"

namespace vernon {

template <int...> struct NewVariableNames {};
/**
 * The type of the names for the newly added variables.
 * @tparam Size If Size is a fixed non-negative integer, then the type of the
 * name is std::array<std::string, Size>. Otherwise the type is
 * std::vector<std::string>.
 */
template <int Size> struct NewVariableNames<Size> {
    typedef std::array<std::string, Size> type;
};

template <> struct NewVariableNames<Eigen::Dynamic> {
    typedef std::vector<std::string> type;
};

template <int Rows, int Cols>
struct NewVariableNames<Rows, Cols> : public NewVariableNames<Eigen::Matrix<double, Rows, Cols>::SizeAtCompileTime> {};

template <int Rows>
struct NewSymmetricVariableNames
    : public NewVariableNames<Rows == Eigen::Dynamic ? Eigen::Dynamic : Rows *(Rows + 1) / 2> {};

namespace internal {
/**
 * Return un-initialized new variable names.
 */
template <int Size>
typename std::enable_if_t<Size >= 0, typename NewVariableNames<Size>::type> createNewVariableNames(int) {
    typename NewVariableNames<Size>::type names;
    return names;
}
/**
 * Return un-initialized new variable names.
 */
template <int Size>
typename std::enable_if_t<Size == Eigen::Dynamic, typename NewVariableNames<Size>::type>
createNewVariableNames(int size) {
    typename NewVariableNames<Eigen::Dynamic>::type names(size);
    return names;
}
/**
 * Set the names of the newly added variables.
 * @param name The common name of all new variables.
 * @param rows The number of rows in the new variables.
 * @param cols The number of columns in the new variables.
 * @pre The size of @p names is @p rows * @p cols.
 */
template <typename Derived> void setVariableNames(const std::string &name, int rows, int cols, Derived *names) {
    if (cols == 1) {
        for (int i = 0; i < rows; ++i) {
            (*names)[i] = name + "(" + std::to_string(i) + ")";
        }
    } else {
        for (int j = 0; j < cols; ++j) {
            for (int i = 0; i < rows; ++i) {
                (*names)[j * rows + i] = name + "(" + std::to_string(i) + "," + std::to_string(j) + ")";
            }
        }
    }
}
} // namespace internal

class MathematicalProgram {
public:
    /** Does not allow copy, move, or assignment. */

    MathematicalProgram &operator=(const MathematicalProgram &) = delete;

    MathematicalProgram(MathematicalProgram &&) = delete;

    MathematicalProgram &operator=(MathematicalProgram &&) = delete;

    MathematicalProgram();

    virtual ~MathematicalProgram();

    using VarType = vernon::symbolic::Symbol::Type;

    /// The optimal cost is +∞ when the problem is globally infeasible.
    static constexpr double kGlobalInfeasibleCost = std::numeric_limits<double>::infinity();
    /// The optimal cost is -∞ when the problem is unbounded.
    static constexpr double UnboundedCost = -std::numeric_limits<double>::infinity();

    /**
     * Adds continuous variables, appending them to an internal vector of any
     * existing vars.
     * The initial guess values for the new variables are set to NaN, to
     * indicate that an initial guess has not been assigned.
     * Callers are expected to add costs
     * and/or constraints to have any effect during optimization.
     * Callers can also set the initial guess of the decision variables through
     * SetInitialGuess() or SetInitialGuessForAllVariables().
     * @param rows  The number of rows in the new variables.
     * @param name The name of the newly added variables
     * @return The VectorDecisionVariable of size rows x 1, containing the new
     * vars (not all the vars stored).
     *
     * Example:
     * @code{.cc}
     * MathematicalProgram prog;
     * auto x = prog.NewContinuousVariables(2, "x");
     * @endcode
     * This adds a 2 x 1 vector containing decision variables into the program.
     * The names of the variables are "x(0)" and "x(1)".
     *
     * The name of the variable is only used for the user in order to ease
     * readability.
     */
    VectorXDecisionVariable newContinuousVariables(int rows, const std::string &name = "x") {
        return newContinuousVariables<Eigen::Dynamic, 1>(rows, 1, name);
    }

    /**
     * Adds continuous variables, appending them to an internal vector of any
     * existing vars.
     * The initial guess values for the new variables are set to NaN, to
     * indicate that an initial guess has not been assigned.
     * Callers are expected to add costs
     * and/or constraints to have any effect during optimization.
     * Callers can also set the initial guess of the decision variables through
     * SetInitialGuess() or SetInitialGuessForAllVariables().
     * @tparam Rows The number of rows of the new variables, in the compile time.
     * @tparam Cols The number of columns of the new variables, in the compile
     * time.
     * @param rows The number of rows in the new variables. When Rows is not
     * Eigen::Dynamic, rows is ignored.
     * @param cols The number of columns in the new variables. When Cols is not
     * Eigen::Dynamic, cols is ignored.
     * @param name All variables will share the same name, but different index.
     * @return The MatrixDecisionVariable of size Rows x Cols, containing the new
     * vars (not all the vars stored).
     *
     * Example:
     * @code{.cc}
     * MathematicalProgram prog;
     * auto x = prog.NewContinuousVariables(2, 3, "X");
     * auto y = prog.NewContinuousVariables<2, 3>(2, 3, "X");
     * @endcode
     * This adds a 2 x 3 matrix decision variables into the program.
     *
     * The name of the variable is only used for the user in order to ease
     * readability.
     */
    template <int Rows = Eigen::Dynamic, int Cols = Eigen::Dynamic>
    MatrixDecisionVariable<Rows, Cols> newContinuousVariables(int rows, int cols, const std::string &name = "X") {
        rows = Rows == Eigen::Dynamic ? rows : Rows;
        cols = Cols == Eigen::Dynamic ? cols : Cols;
        auto names =
            internal::createNewVariableNames<Eigen::Matrix<double, Rows, Cols>::SizeAtCompileTime>(rows * cols);
        internal::setVariableNames(name, rows, cols, &names);
        return newVariables<Rows, Cols>(VarType::Continuous, names, rows, cols);
    }

    /**
     * Adds continuous variables, appending them to an internal vector of any
     * existing vars.
     * The initial guess values for the new variables are set to NaN, to
     * indicate that an initial guess has not been assigned.
     * Callers are expected to add costs
     * and/or constraints to have any effect during optimization.
     * Callers can also set the initial guess of the decision variables through
     * SetInitialGuess() or SetInitialGuessForAllVariables().
     * @tparam Rows  The number of rows in the new variables.
     * @tparam Cols  The number of columns in the new variables. The default is 1.
     * @param name All variables will share the same name, but different index.
     * @return The MatrixDecisionVariable of size rows x cols, containing the new
     * vars (not all the vars stored).
     *
     * Example:
     * @code{.cc}
     * MathematicalProgram prog;
     * auto x = prog.NewContinuousVariables<2, 3>("X");
     * @endcode
     * This adds a 2 x 3 matrix decision variables into the program.
     *
     * The name of the variable is only used for the user in order to ease
     * readability.
     */
    template <int Rows, int Cols = 1>
    MatrixDecisionVariable<Rows, Cols> newContinuousVariables(const std::string &name = "X") {
        return newContinuousVariables<Rows, Cols>(Rows, Cols, name);
    }

    /*
     * Adds new variables to MathematicalProgram.
     */
    template <int Rows, int Cols>
    MatrixDecisionVariable<Rows, Cols>
    newVariables(VarType type, const typename NewVariableNames<Rows, Cols>::type &names, int rows, int cols) {
        MatrixDecisionVariable<Rows, Cols> decision_variable_matrix;
        decision_variable_matrix.resize(rows, cols);
        newVariablesImpl(type, names, false, decision_variable_matrix);
        return decision_variable_matrix;
    }

    template <typename T>
    void newVariablesImpl(VarType type, const T &names, bool is_symmetric,
                          Eigen::Ref<MatrixXDecisionVariable> decision_variable_matrix) {
        int rows = decision_variable_matrix.rows();
        int cols = decision_variable_matrix.cols();
        assert(!is_symmetric || rows == cols);
        int num_new_vars = 0;
        if (!is_symmetric) {
            num_new_vars = rows * cols;
        } else {
            num_new_vars = rows * (rows + 1) / 2;
        }
        assert(static_cast<int>(names.size()) == num_new_vars);
        int row_index = 0;
        int col_index = 0;
        for (int i = 0; i < num_new_vars; ++i) {
            decision_variables_.emplace_back(names[i], type);
            const int new_var_index = decision_variables_.size() - 1;
            decision_variable_index_.insert(std::make_pair(decision_variables_[new_var_index].getId(), new_var_index));
            decision_variable_matrix(row_index, col_index) = decision_variables_[new_var_index];
            // If the matrix is not symmetric, then store the variable in column
            // major.
            if (!is_symmetric) {
                if (row_index + 1 < rows) {
                    ++row_index;
                } else {
                    ++col_index;
                    row_index = 0;
                }
            } else {
                // If the matrix is symmetric, then the decision variables are the lower
                // triangular part of the symmetric matrix, also stored in column major.
                if (row_index != col_index) {
                    decision_variable_matrix(col_index, row_index) = decision_variable_matrix(row_index, col_index);
                }
                if (row_index + 1 < rows) {
                    ++row_index;
                } else {
                    ++col_index;
                    row_index = col_index;
                }
            }
        }
        appendNanToEnd(num_new_vars, &x_initial_guess_);
    }

    /** Getter for number of variables in the optimization program */
    int num_vars() const { return decision_variables_.size(); }

    /**
     * Returns the mapping from a decision variable ID to its index in the vector
     * containing all the decision variables in the mathematical program.
     */
    const std::unordered_map<Symbol::Id, int> &decision_variable_index() const { return decision_variable_index_; }

    /** Getter for the initial guess */
    const Eigen::VectorXd &initial_guess() const { return x_initial_guess_; }

    /// Getter for the required capability on the solver, given the
    /// cost/constraint/variable types in the program.
    const vernon::ProgramAttributes &required_capabilities() const { return required_capabilities_; }

    /**
     * See @ref set_solver_option for more details.
     * Set the double-valued options.
     */
    void setSolverOption(const SolverId &solver_id, const std::string &solver_option, double option_value) {
        solver_options_.setOption(solver_id, solver_option, option_value);
    }

    /**
     * See @ref set_solver_option for more details.
     * Set the integer-valued options.
     */
    void setSolverOption(const SolverId &solver_id, const std::string &solver_option, int option_value) {
        solver_options_.setOption(solver_id, solver_option, option_value);
    }

    /**
     * See @ref set_solver_option for more details.
     * Set the string-valued options.
     */
    void setSolverOption(const SolverId &solver_id, const std::string &solver_option, const std::string &option_value) {
        solver_options_.setOption(solver_id, solver_option, option_value);
    }

    /**
     * Overwrite the stored solver options inside MathematicalProgram with the
     * provided solver options.
     */
    void setSolverOptions(const SolverOptions &solver_options) { solver_options_ = solver_options; }

    /**
     * Returns the solver options stored inside MathematicalProgram.
     */
    const SolverOptions &solver_options() const { return solver_options_; }

    /** AddBoundingBoxConstraint
     *
     * Adds bounding box constraints referencing potentially a
     * subset of the decision variables (defined in the vars parameter).
     * Example
     * \code{.cc}
     * MathematicalProgram prog;
     * auto x = prog.NewContinuousVariables<2>("x");
     * auto y = prog.NewContinuousVariables<1>("y");
     * Eigen::Vector3d lb(0, 1, 2);
     * Eigen::Vector3d ub(1, 2, 3);
     * // Imposes the constraint
     * // 0 ≤ x(0) ≤ 1
     * // 1 ≤ x(1) ≤ 2
     * // 2 ≤ y    ≤ 3
     * prog.AddBoundingBoxConstraint(lb, ub, {x, y});
     * \endcode
     *
     */
    Binding<BoundingBoxConstraint> addBoundingBoxConstraint(const Eigen::Ref<const Eigen::VectorXd> &lb,
                                                            const Eigen::Ref<const Eigen::VectorXd> &ub,
                                                            const VariableRefList &vars) {
        return addBoundingBoxConstraint(lb, ub, concatenateVariableRefList(vars));
    }

    /**
     * Adds bounding box constraints referencing potentially a subset of the
     * decision variables.
     * @param lb The lower bound.
     * @param ub The upper bound.
     * @param vars Will imposes constraint lb(i, j) <= vars(i, j) <= ub(i, j).
     * @return The newly constructed BoundingBoxConstraint.
     */
    Binding<BoundingBoxConstraint> addBoundingBoxConstraint(const Eigen::Ref<const Eigen::MatrixXd> &lb,
                                                            const Eigen::Ref<const Eigen::MatrixXd> &ub,
                                                            const Eigen::Ref<const MatrixXDecisionVariable> &vars);

    /**
     * Adds bounds for a single variable.
     * @param lb Lower bound.
     * @param ub Upper bound.
     * @param var The decision variable.
     */
    Binding<BoundingBoxConstraint> addBoundingBoxConstraint(double lb, double ub, const Symbol &var) {
        MatrixDecisionVariable<1, 1> var_matrix(var);
        return addBoundingBoxConstraint(Vector1d(lb), Vector1d(ub), var_matrix);
    }

    /**
     * Adds the same scalar lower and upper bound to every variable in the list.
     * @param lb Lower bound.
     * @param ub Upper bound.
     * @param vars The decision variables.
     *
     */
    Binding<BoundingBoxConstraint> addBoundingBoxConstraint(double lb, double ub, const VariableRefList &vars) {
        return addBoundingBoxConstraint(lb, ub, concatenateVariableRefList(vars));
    }

    /**
     * Adds the same scalar lower and upper bound to every variable in @p vars.
     * @tparam Derived An Eigen Vector type with Variable as the scalar
     * type.
     * @param lb Lower bound.
     * @param ub Upper bound.
     * @param vars The decision variables.
     *
     */
    template <typename Derived>
    typename std::enable_if_t<std::is_same_v<typename Derived::Scalar, Symbol> && Derived::ColsAtCompileTime == 1,
                              Binding<BoundingBoxConstraint>>
    addBoundingBoxConstraint(double lb, double ub, const Eigen::MatrixBase<Derived> &vars) {
        const int kSize = Derived::RowsAtCompileTime;
        return addBoundingBoxConstraint(Eigen::Matrix<double, kSize, 1>::Constant(vars.size(), lb),
                                        Eigen::Matrix<double, kSize, 1>::Constant(vars.size(), ub), vars);
    }

    /**
     * Adds the same scalar lower and upper bound to every variable in @p vars.
     * @tparam Derived An Eigen::Matrix with Variable as the scalar
     * type. The matrix has unknown number of columns at compile time, or has
     * more than one column.
     * @param lb Lower bound.
     * @param ub Upper bound.
     * @param vars The decision variables.
     */
    template <typename Derived>
    typename std::enable_if_t<std::is_same_v<typename Derived::Scalar, Symbol> && Derived::ColsAtCompileTime != 1,
                              Binding<BoundingBoxConstraint>>
    addBoundingBoxConstraint(double lb, double ub, const Eigen::MatrixBase<Derived> &vars) {
        const int kSize = Derived::RowsAtCompileTime != Eigen::Dynamic && Derived::ColsAtCompileTime != Eigen::Dynamic
                              ? Derived::RowsAtCompileTime * Derived::ColsAtCompileTime
                              : Eigen::Dynamic;
        Eigen::Matrix<Symbol, kSize, 1> flat_vars(vars.size());
        for (int j = 0; j < vars.cols(); ++j) {
            for (int i = 0; i < vars.rows(); ++i) {
                flat_vars(j * vars.rows() + i) = vars(i, j);
            }
        }
        return addBoundingBoxConstraint(Eigen::Matrix<double, kSize, 1>::Constant(vars.size(), lb),
                                        Eigen::Matrix<double, kSize, 1>::Constant(vars.size(), ub), flat_vars);
    }

    /** Returns the index of the decision variable. Internally the solvers thinks
     * all variables are stored in an array, and it accesses each individual
     * variable using its index. This index is used when adding constraints
     * and costs for each solver.
     * @pre{@p var is a decision variable in the mathematical program, otherwise
     * this function throws a runtime error.}
     */
    [[nodiscard]] int findDecisionVariableIndex(const DecisionVariable &var) const;

    /**
     * Adds a generic constraint to the program. This should
     * only be used if a more specific type of constraint is not
     * available, as it may require the use of a significantly more
     * expensive solver.
     *
     * @note If @p binding.evaluator()->num_constraints() == 0, then this
     * constraint is not added into the MathematicalProgram. We return @p binding
     * directly.
     */
    Binding<Constraint> addConstraint(const Binding<Constraint> &binding);

    /**
     * Adds one row of constraint lb <= e <= ub where @p e is a symbolic
     * expression.
     * @throws std::exception if
     * 1. <tt>lb <= e <= ub</tt> is a trivial constraint such as 1 <= 2 <= 3.
     * 2. <tt>lb <= e <= ub</tt> is unsatisfiable such as 1 <= -5 <= 3
     *
     * @param e A symbolic expression of the decision variables.
     * @param lb A scalar, the lower bound.
     * @param ub A scalar, the upper bound.
     *
     * The resulting constraint may be a BoundingBoxConstraint, LinearConstraint,
     * LinearEqualityConstraint, QuadraticConstraint, or ExpressionConstraint,
     * depending on the arguments.  Constraints of the form x == 1 (which could
     * be created as a BoundingBoxConstraint or LinearEqualityConstraint) will be
     * constructed as a LinearEqualityConstraint.
     */
    Binding<Constraint> addConstraint(const vernon::symbolic::Expression &e, double lb, double ub);

    /**
     * Adds constraints represented by symbolic expressions to the program. It
     * throws if <tt>lb <= v <= ub</tt> includes trivial/unsatisfiable
     * constraints.
     *
     * @overload Binding<Constraint> addConstraint(const symbolic::Expression& e,
     *    double lb, double ub)
     *
     */
    Binding<Constraint> addConstraint(const Eigen::Ref<const MatrixX<vernon::symbolic::Expression>> &v,
                                      const Eigen::Ref<const Eigen::MatrixXd> &lb,
                                      const Eigen::Ref<const Eigen::MatrixXd> &ub);

    Binding<BoundingBoxConstraint> addConstraint(const Binding<BoundingBoxConstraint> &binding);

    /**
     * Adds linear constraints referencing potentially a subset
     * of the decision variables (defined in the vars parameter).
     *
     */
    Binding<LinearConstraint> addConstraint(const Binding<LinearConstraint> &binding);

    /**
     * Adds linear equality constraints referencing potentially a
     * subset of the decision variables.
     *
     */
    Binding<LinearEqualityConstraint> addConstraint(const Binding<LinearEqualityConstraint> &binding);

    /** AddLinearEqualityConstraint
     *
     * Adds linear equality constraints referencing potentially a subset of
     * the decision variables.
     *
     * Example: to add two equality constraints which only depend on two of the
     * elements of x, you could use
     * @code{.cc}
     *   auto x = prog.NewContinuousVariables(6,"myvar");
     *   Eigen::Matrix2d Aeq;
     *   Aeq << -1, 2,
     *           1, 1;
     *   Eigen::Vector2d beq(1, 3);
     *   prog.AddLinearEqualityConstraint(Aeq, beq, {x.segment<1>(2),
     *                                    x.segment<1>(5)});
     * @endcode
     * The code above imposes constraints
     * @f[-x(2) + 2x(5) = 1 @f]
     * @f[ x(2) +  x(5) = 3 @f]
     *
     */
    Binding<LinearEqualityConstraint> addLinearEqualityConstraint(const Eigen::Ref<const Eigen::MatrixXd> &Aeq,
                                                                  const Eigen::Ref<const Eigen::VectorXd> &beq,
                                                                  const VariableRefList &vars) {
        return addLinearEqualityConstraint(Aeq, beq, concatenateVariableRefList(vars));
    }

    Binding<LinearEqualityConstraint>
    addLinearEqualityConstraint(const Eigen::Ref<const Eigen::MatrixXd> &Aeq,
                                const Eigen::Ref<const Eigen::VectorXd> &beq,
                                const Eigen::Ref<const VectorXDecisionVariable> &vars);

    /**
     * Adds a generic constraint to the program.  This should
     * only be used if a more specific type of constraint is not
     * available, as it may require the use of a significantly more
     * expensive solver.
     *
     */
    template <typename C> auto addConstraint(std::shared_ptr<C> con, const VariableRefList &vars) {
        return addConstraint(con, concatenateVariableRefList(vars));
    }

    /**
     * Adds a generic constraint to the program.  This should
     * only be used if a more specific type of constraint is not
     * available, as it may require the use of a significantly more
     * expensive solver.
     */
    template <typename C>
    auto addConstraint(std::shared_ptr<C> con, const Eigen::Ref<const VectorXDecisionVariable> &vars) {
        return addConstraint(createBinding(con, vars));
    }

    /**
     * Getter for all generic constraints
     */
    const std::vector<Binding<Constraint>> &generic_constraints() const {
        return generic_constraints_;
    } // e.g. for snopt_user_fun

    /** Getter for linear *inequality* constraints. Note that this does not
     * include linear_equality_constraints() nor bounding_box_constraints(). See
     * also GetAllLinearConstraints(). */
    const std::vector<Binding<LinearConstraint>> &linear_constraints() const { return linear_constraints_; }

    /**
     * Getter for linear equality constraints. Note that this only includes
     * constraints that were added explicitly as LinearEqualityConstraint or
     * which were added symbolically (and their equality constraint nature was
     * uncovered). There may be bounding_box_constraints() and
     * linear_constraints() whose lower bounds also equal their upper bounds.
     */
    const std::vector<Binding<LinearEqualityConstraint>> &linear_equality_constraints() const {
        return linear_equality_constraints_;
    }

    /** Getter for all bounding box constraints */
    const std::vector<Binding<BoundingBoxConstraint>> &bounding_box_constraints() const { return bbox_constraints_; }

    /**
     * Adds a generic cost to the optimization program.
     */
    Binding<Cost> addCost(const Binding<Cost> &binding);

    /**
     * Adds a cost type to the optimization program.
     * @param obj The added objective.
     * @param vars The decision variables on which the cost depend.
     */
    template <typename C>
    auto addCost(const std::shared_ptr<C> &obj, const Eigen::Ref<const VectorXDecisionVariable> &vars) {
        // Redirect to the appropriate type
        // Use auto to enable the overloading method to upcast if needed
        return addCost(createBinding(obj, vars));
    }

    /**
     * Adds a cost term of the form c'*x.
     * Applied to a subset of the variables and pushes onto
     * the linear cost data structure.
     */
    Binding<LinearCost> addCost(const Binding<LinearCost> &binding);

    /**
     * Adds a linear cost term of the form a'*x + b.
     * @param e A linear symbolic expression.
     * @pre e is a linear expression a'*x + b, where each entry of x is a decision
     * variable in the mathematical program.
     * @return The newly added linear constraint, together with the bound
     * variables.
     */
    // Binding<LinearCost> AddLinearCost(const Expression& e);

    /**
     * Adds a linear cost term of the form a'*x + b.
     * Applied to a subset of the variables and pushes onto
     * the linear cost data structure.
     */
    Binding<LinearCost> addLinearCost(const Eigen::Ref<const Eigen::VectorXd> &a, double b,
                                      const VariableRefList &vars) {
        return addLinearCost(a, b, concatenateVariableRefList((vars)));
    }

    /**
     * Adds a linear cost term of the form a'*x + b.
     * Applied to a subset of the variables and pushes onto
     * the linear cost data structure.
     */
    Binding<LinearCost> addLinearCost(const Eigen::Ref<const Eigen::VectorXd> &a, double b,
                                      const Eigen::Ref<const VectorXDecisionVariable> &vars);

    /**
     * Adds a linear cost term of the form a'*x.
     * Applied to a subset of the variables and pushes onto
     * the linear cost data structure.
     */
    template <typename VarType>
    Binding<LinearCost> addLinearCost(const Eigen::Ref<const Eigen::VectorXd> &a, const VarType &vars) {
        const double b = 0.;
        return addLinearCost(a, b, vars);
    }

    /**
     * Adds a cost term of the form 0.5*x'*Q*x + b'x.
     * Applied to subset of the variables and pushes onto
     * the quadratic cost data structure.
     */
    Binding<QuadraticCost> addCost(const Binding<QuadraticCost> &binding);

    /**
     * Add a quadratic cost term of the form 0.5*x'*Q*x + b'*x + c.
     * @param e A quadratic symbolic expression.
     * @param is_convex Whether the cost is already known to be convex. If
     * is_convex=nullopt (the default), then Drake will determine if `e` is a
     * convex quadratic cost or not. To improve the computation speed, the user
     * can set is_convex if the user knows whether the cost is convex or not.
     * @throws std::exception if the expression is not quadratic.
     * @return The newly added cost together with the bound variables.
     */
    // Binding<QuadraticCost> AddQuadraticCost(
    //        const Expression& e,
    //        std::optional<bool> is_convex = std::nullopt);

    /**
     * Adds a cost term of the form 0.5*x'*Q*x + b'x.
     * Applied to subset of the variables.
     * @param is_convex Whether the cost is already known to be convex. If
     * is_convex=nullopt (the default), then Drake will determine if this is a
     * convex quadratic cost or not (by checking if matrix Q is positive
     * semidefinite or not). To improve the computation speed, the user can set
     * is_convex if the user knows whether the cost is convex or not.
     */
    Binding<QuadraticCost> addQuadraticCost(const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                            const Eigen::Ref<const Eigen::VectorXd> &b, const VariableRefList &vars,
                                            std::optional<bool> is_convex = std::nullopt) {
        return addQuadraticCost(Q, b, concatenateVariableRefList(vars), is_convex);
    }

    /**
     * Adds a cost term of the form 0.5*x'*Q*x + b'x + c
     * Applied to subset of the variables.
     * @param is_convex Whether the cost is already known to be convex. If
     * is_convex=nullopt (the default), then Drake will determine if this is a
     * convex quadratic cost or not. To improve the computation speed, the user
     * can set is_convex if the user knows whether the cost is convex or not.
     */
    Binding<QuadraticCost> addQuadraticCost(const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                            const Eigen::Ref<const Eigen::VectorXd> &b, double c,
                                            const Eigen::Ref<const VectorXDecisionVariable> &vars,
                                            std::optional<bool> is_convex = std::nullopt);

    /**
     * Adds a cost term of the form 0.5*x'*Q*x + b'x
     * Applied to subset of the variables.
     * @param is_convex Whether the cost is already known to be convex. If
     * is_convex=nullopt (the default), then Drake will determine if this is a
     * convex quadratic cost or not. To improve the computation speed, the user
     * can set is_convex if the user knows whether the cost is convex or not.
     */
    Binding<QuadraticCost> addQuadraticCost(const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                            const Eigen::Ref<const Eigen::VectorXd> &b,
                                            const Eigen::Ref<const VectorXDecisionVariable> &vars,
                                            std::optional<bool> is_convex = std::nullopt);

    /**
     * Adds a cost term of the form (x-x_desired)'*Q*(x-x_desired).
     */
    Binding<QuadraticCost> addQuadraticErrorCost(const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                 const Eigen::Ref<const Eigen::VectorXd> &x_desired,
                                                 const VariableRefList &vars) {
        return addQuadraticErrorCost(Q, x_desired, concatenateVariableRefList(vars));
    }

    /**
     * Adds a cost term of the form (x-x_desired)'*Q*(x-x_desired).
     */
    Binding<QuadraticCost> addQuadraticErrorCost(const Eigen::Ref<const Eigen::MatrixXd> &Q,
                                                 const Eigen::Ref<const Eigen::VectorXd> &x_desired,
                                                 const Eigen::Ref<const VectorXDecisionVariable> &vars);

    /**
     * Getter returning all costs.
     * @returns Vector of all cost bindings.
     * @note The group ordering may change as more cost types are added.
     */
    [[nodiscard]] std::vector<Binding<Cost>> getAllCosts() const;

    /** Getter for linear costs. */
    const std::vector<Binding<LinearCost>> &linear_costs() const { return linear_costs_; }

    /** Getter for quadratic costs. */
    const std::vector<Binding<QuadraticCost>> &quadratic_costs() const { return quadratic_costs_; }

    /**
     * Sets the initial guess for a single variable @p decision_variable.
     * The guess is stored as part of this program.
     * @pre decision_variable is a registered decision variable in the program.
     * @throws std::exception if precondition is not satisfied.
     */
    void setInitialGuess(const Symbol &decision_variable, double variable_guess_value);

    /**
     * Sets the initial guess for the decision variables stored in
     * @p decision_variable_mat to be @p x0.
     * The guess is stored as part of this program.
     */
    template <typename DerivedA, typename DerivedB>
    void setInitialGuess(const Eigen::MatrixBase<DerivedA> &decision_variable_mat,
                         const Eigen::MatrixBase<DerivedB> &x0) {
        assert(decision_variable_mat.rows() == x0.rows());
        assert(decision_variable_mat.cols() == x0.cols());
        for (int i = 0; i < decision_variable_mat.rows(); ++i) {
            for (int j = 0; j < decision_variable_mat.cols(); ++j) {
                setInitialGuess(decision_variable_mat(i, j), x0(i, j));
            }
        }
    }

    /**
     * Set the initial guess for ALL decision variables.
     * Note that variables begin with a default initial guess of NaN to indicate
     * that no guess is available.
     * @param x0 A vector of appropriate size (num_vars() x 1).
     */
    template <typename Derived> void setInitialGuessForAllVariables(const Eigen::MatrixBase<Derived> &x0) {
        assert(x0.rows() == num_vars() && x0.cols() == 1);
        x_initial_guess_ = x0;
    }

    static void appendNanToEnd(int new_var_size, Eigen::VectorXd *vector);

    /*
     * Given a matrix of decision variables, checks if every entry in the
     * matrix is a decision variable in the program; throws a runtime
     * error if any variable is not a decision variable in the program.
     * @param vars A vector of variables.
     */
    void checkIsDecisionVariable(const VectorXDecisionVariable &vars) const;

    /**
     * Evaluates the value of some binding, for some input value for all
     * decision variables.
     * @param binding A Binding whose variables are decision variables in this
     * program.
     * @param prog_var_vals The value of all the decision variables in this
     * program.
     * @throws std::exception if the size of `prog_var_vals` is invalid.
     */
    template <typename C, typename DerivedX>
    typename std::enable_if_t<is_eigen_vector<DerivedX>::value, VectorX<typename DerivedX::Scalar>>
    evalBinding(const Binding<C> &binding, const Eigen::MatrixBase<DerivedX> &prog_var_vals) const {
        using Scalar = typename DerivedX::Scalar;
        if (prog_var_vals.rows() != num_vars()) {
            std::ostringstream oss;
            oss << "The input binding variable is not in the right size. Expects " << num_vars()
                << " rows, but it actually has " << prog_var_vals.rows() << " rows.\n";
            throw std::logic_error(oss.str());
        }
        VectorX<Scalar> binding_x(binding.getNumElements());
        VectorX<Scalar> binding_y(binding.evaluator()->num_outputs());
        for (int i = 0; i < static_cast<int>(binding.getNumElements()); ++i) {
            binding_x(i) = prog_var_vals(findDecisionVariableIndex(binding.variables()(i)));
        }
        binding.evaluator()->eval(binding_x, &binding_y);
        return binding_y;
    }

    /*
     * Ensure a binding is valid *before* adding it to the program.
     * @pre The binding has not yet been registered.
     * @pre The decision variables have been registered.
     * @throws std::exception if the binding is invalid.
     * @returns true if the binding is non-trivial (>= 1 output); when false,
     *   this program should avoid adding the binding to its internal state.
     */
    template <typename C> [[nodiscard]] bool checkBinding(const Binding<C> &binding) const;

    /// \brief check if math program has hessian information
    /// TODO: current implement will only use guass newton, funtuer can optional enable full newton
    bool supportHessian() const { return support_guass_newton_; }

private:
    // Use std::vector here instead of Eigen::VectorX because std::vector performs
    // much better when pushing new variables into the container.
    std::vector<DecisionVariable> decision_variables_;
    // maps the ID of a symbolic variable to the index of the variable stored
    // in the optimization program.
    std::unordered_map<vernon::symbolic::Symbol::Id, int> decision_variable_index_{};
    // std::vector<Binding<VisualizationCallback>> visualization_callbacks_;

    std::vector<Binding<BoundingBoxConstraint>> bbox_constraints_;
    std::vector<Binding<Constraint>> generic_constraints_;
    std::vector<Binding<LinearConstraint>> linear_constraints_;
    std::vector<Binding<LinearEqualityConstraint>> linear_equality_constraints_;
    vernon::ProgramAttributes required_capabilities_;

    std::vector<Binding<Cost>> generic_costs_;
    std::vector<Binding<QuadraticCost>> quadratic_costs_;
    std::vector<Binding<LinearCost>> linear_costs_;
    // std::vector<Binding<L2NormCost>> l2norm_costs_;

    Eigen::VectorXd x_initial_guess_;

    // The actual per-solver customization options.
    SolverOptions solver_options_;

    // hint of weather solvers can take hessian infomation or not
    bool support_full_newton_{true};
    bool support_guass_newton_{true};
};

} // namespace vernon

#endif // VERNON_MATHEMATICAL_PROGRAM_H

#ifndef VERNON_PROGRAM_MODEL_H
#define VERNON_PROGRAM_MODEL_H

#include <memory>
#include <vector>

#include <Eigen/Core>
#include <Eigen/SparseCore>

#include "math/optimization/mathematical_program.h"

namespace vernon::internal {

/**
 * Flattens a MathematicalProgram into the index-based form the QP-based solvers work on:
 * merged variable bounds, a cost with gradient, and constraint rows lb <= c(x) <= ub with a sparse Jacobian.
 * Bounding box constraints become variable bounds; every other constraint contributes rows in program order.
 *
 * Derivatives are taken per binding with autodiff seeded only on that binding's variables, so the cost of a
 * linearization grows with the binding sizes rather than with the total variable count.
 *
 * Linear costs, convex quadratic costs and linear constraints are exact. Generic costs, non-convex quadratic
 * costs and generic constraints are "elements": their curvature is not known in closed form, and elementHessian()
 * differentiates their gradients numerically.
 */
class ProgramModel {
public:
    struct Element {
        enum class Kind { Cost, Constraint };
        Kind kind;
        /// Program indices of the element's variables, in binding order.
        std::vector<int> vars;
        /// Rows of a constraint element; unused for costs.
        int first_row{0};
        int num_rows{0};
    };

    struct Linearization {
        double cost{0.0};
        Eigen::VectorXd cost_gradient;
        /// c(x) for every row.
        Eigen::VectorXd row_values;
        /// d c / d x as (row, program variable) triplets; duplicates are summed.
        std::vector<Eigen::Triplet<double>> jacobian;
        /// Per element, the local derivative: num_rows x |vars| for constraints, 1 x |vars| for costs.
        std::vector<Eigen::MatrixXd> element_derivatives;
    };

    explicit ProgramModel(const MathematicalProgram &prog);

    [[nodiscard]] int numVars() const { return num_vars_; }
    [[nodiscard]] int numRows() const { return num_rows_; }
    [[nodiscard]] const Eigen::VectorXd &lowerBound() const { return lower_; }
    [[nodiscard]] const Eigen::VectorXd &upperBound() const { return upper_; }
    [[nodiscard]] const Eigen::VectorXd &rowLower() const { return row_lower_; }
    [[nodiscard]] const Eigen::VectorXd &rowUpper() const { return row_upper_; }
    [[nodiscard]] const std::vector<Element> &elements() const { return elements_; }

    /// True when every cost is linear or convex quadratic and every row is linear.
    [[nodiscard]] bool isConvexQuadraticProgram() const { return elements_.empty(); }
    /// False when some variable has lower bound > upper bound.
    [[nodiscard]] bool boundsConsistent() const;

    [[nodiscard]] Linearization linearize(const Eigen::VectorXd &x, bool with_derivatives) const;
    /// Derivative of element e at its local variable values, shaped like Linearization::element_derivatives[e].
    [[nodiscard]] Eigen::MatrixXd elementDerivative(size_t e, const Eigen::VectorXd &local) const;
    /**
     * Hessian of element e's term of f + y'c over the element's variables, by central differences of its autodiff
     * gradient (error ~ h^2 on smooth functions). y holds one multiplier per row and is unused for cost elements.
     */
    [[nodiscard]] Eigen::MatrixXd elementHessian(size_t e, const Eigen::VectorXd &x, const Eigen::VectorXd &y) const;
    [[nodiscard]] double cost(const Eigen::VectorXd &x) const;
    [[nodiscard]] Eigen::VectorXd rowValues(const Eigen::VectorXd &x) const;
    /// L1 norm of the bound violation of the rows.
    [[nodiscard]] double rowViolation(const Eigen::VectorXd &row_values) const;
    [[nodiscard]] Eigen::VectorXd clampToBounds(const Eigen::VectorXd &x) const;

    /// Upper triangle of the exact Hessian of the linear and convex quadratic costs.
    [[nodiscard]] Eigen::SparseMatrix<double> convexQuadraticHessian() const;
    [[nodiscard]] const std::vector<Eigen::Triplet<double>> &convexQuadraticHessianTriplets() const {
        return quadratic_hessian_;
    }

    /**
     * Rows of the QP in the step d around x: first the constraint rows
     *   row_lower - row_values <= J d <= row_upper - row_values,
     * then one row per variable with a finite bound: lower - x <= d <= upper - x.
     * Passing modified row_values (e.g. for a second-order correction) shifts only the constraint rows.
     */
    void assembleRows(const Eigen::VectorXd &x, const Linearization &lin, Eigen::SparseMatrix<double> *A,
                      Eigen::VectorXd *l, Eigen::VectorXd *u) const;

private:
    struct CostTerm {
        enum class Kind { Linear, ConvexQuadratic, Generic };
        Kind kind;
        std::shared_ptr<Cost> evaluator;
        std::vector<int> vars;
        Eigen::MatrixXd Q; ///< Symmetric part, ConvexQuadratic only.
        Eigen::VectorXd b; ///< Linear coefficient for Linear and ConvexQuadratic.
        double c{0.0};
        int element{-1};
    };

    struct RowBlock {
        std::shared_ptr<Constraint> evaluator;
        std::vector<int> vars;
        int first_row{0};
        int element{-1};
    };

    [[nodiscard]] std::vector<int> indicesOf(const MathematicalProgram &prog,
                                             const VectorXDecisionVariable &vars) const;
    void addRows(const MathematicalProgram &prog, const std::shared_ptr<Constraint> &evaluator,
                 const VectorXDecisionVariable &vars, bool linear);

    int num_vars_{0};
    int num_rows_{0};
    Eigen::VectorXd lower_;
    Eigen::VectorXd upper_;
    Eigen::VectorXd row_lower_;
    Eigen::VectorXd row_upper_;
    std::vector<CostTerm> costs_;
    std::vector<RowBlock> rows_;
    std::vector<Element> elements_;
    std::vector<std::shared_ptr<EvaluatorBase>> element_evaluators_;
    std::vector<Eigen::Triplet<double>> quadratic_hessian_;
    std::vector<int> bounded_vars_;
};

} // namespace vernon::internal

#endif // VERNON_PROGRAM_MODEL_H

//
// Created by teh on 11/8/2024.
//
#include "create_constraint.h"
#include "math/decision_variable.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <sstream>

using std::find;
using std::isfinite;
using std::make_shared;
using std::numeric_limits;
using std::ostringstream;
using std::runtime_error;
using std::set;
using std::shared_ptr;
using std::unordered_map;
using std::vector;

namespace vernon {

const double kInf = numeric_limits<double>::infinity();

/** Todo incomplete parser mechanism */
Binding<Constraint> parseConstraint(const Eigen::Ref<const VectorX<symbolic::Expression>> &v,
                                    const Eigen::Ref<const Eigen::VectorXd> &lb,
                                    const Eigen::Ref<const Eigen::VectorXd> &ub) {
    assert(v.rows() == lb.rows() && v.rows() == ub.rows());

    // if (!IsAffine(v)) {
    //    // Quadratic constraints.
    //    if (v.size() == 1 && v[0].is_polynomial()) {
    //        const symbolic::Polynomial poly{v[0]};
    //        if (poly.TotalDegree() == 2) {
    //            return ParseQuadraticConstraint(v[0], lb[0], ub[0]);
    //        }
    //    }

    //    auto constraint = make_shared<ExpressionConstraint>(v, lb, ub);
    //    return CreateBinding(constraint, constraint->vars());
    //}  // else, continue on to linear-specific version below.

    if ((ub - lb).isZero()) {
        return parseLinearEqualityConstraint(v, lb);
    }

    // Setup map_var_to_index and vars.
    // such that map_var_to_index[vars(i)] = i
    VectorXDecisionVariable vars;
    unordered_map<symbolic::Symbol::Id, int> map_var_to_index;
    std::tie(vars, map_var_to_index) = extractVariablesFromExpression(v);

    // Construct A, new_lb, new_ub. map_var_to_index is used here.
    Eigen::MatrixXd A{Eigen::MatrixXd::Zero(v.size(), vars.size())};
    Eigen::VectorXd new_lb{v.size()};
    Eigen::VectorXd new_ub{v.size()};
    // We will determine if lb <= v <= ub is a bounding box constraint, namely
    // x_lb <= x <= x_ub.
    bool is_v_bounding_box = true;
    Eigen::RowVectorXd Ai(A.cols());
    for (int i = 0; i < v.size(); ++i) {
        double constant_term = 0;
        int num_vi_variables = decomposeAffineExpression(v(i), map_var_to_index, &Ai, &constant_term);
        A.row(i) = Ai;
        if (num_vi_variables == 0 && !(lb(i) <= constant_term && constant_term <= ub(i))) {
            // Unsatisfiable constraint with no variables, such as 1 <= 0 <= 2
            std::ostringstream oss;
            oss << "Constraint " << lb(i) << " <= " << v(i).to_string() << " <= " << ub(i)
                << " is unsatisfiable but called with ParseConstraint.";
            throw std::runtime_error(oss.str());

        } else {
            new_lb(i) = lb(i) - constant_term;
            new_ub(i) = ub(i) - constant_term;
            assert(!std::isnan(new_lb(i)));
            assert(!std::isnan(new_ub(i)));
            if (num_vi_variables != 1) {
                is_v_bounding_box = false;
            }
        }
    }
    if (is_v_bounding_box) {
        // If every lb(i) <= v(i) <= ub(i) is a bounding box constraint, then
        // formulate a bounding box constraint x_lb <= x <= x_ub
        VectorXDecisionVariable bounding_box_x(v.size());
        for (int i = 0; i < v.size(); ++i) {
            // v(i) is in the form of c * x
            double x_coeff = 0;
            for (const auto &x : v(i).freeSymbols()) {
                const double coeff = A(i, map_var_to_index[x.getId()]);
                if (coeff != 0) {
                    x_coeff += coeff;
                    bounding_box_x(i) = x;
                }
            }
            if (x_coeff > 0) {
                new_lb(i) /= x_coeff;
                new_ub(i) /= x_coeff;
            } else {
                const double lb_i = new_lb(i);
                new_lb(i) = new_ub(i) / x_coeff;
                new_ub(i) = lb_i / x_coeff;
            }
            assert(!std::isnan(new_lb(i)));
            assert(!std::isnan(new_ub(i)));
        }
        return createBinding(make_shared<BoundingBoxConstraint>(new_lb, new_ub), bounding_box_x);
    }

    return createBinding(make_shared<LinearConstraint>(A, new_lb, new_ub), vars);
}

Binding<LinearEqualityConstraint>
parseLinearEqualityConstraintImpl(const Eigen::Ref<const VectorX<symbolic::Expression>> &v,
                                  const Eigen::Ref<const Eigen::VectorXd> &b) {
    assert(v.rows() == b.rows());
    VectorX<symbolic::Symbol> vars;
    unordered_map<symbolic::Symbol::Id, int> map_var_to_index;
    std::tie(vars, map_var_to_index) = extractVariablesFromExpression(v);
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(v.rows(), vars.rows());
    Eigen::VectorXd beq = Eigen::VectorXd::Zero(v.rows());
    Eigen::RowVectorXd Ai(A.cols());
    for (int i = 0; i < v.rows(); ++i) {
        double constant_term(0);
        decomposeAffineExpression(v(i), map_var_to_index, &Ai, &constant_term);
        A.row(i) = Ai;
        beq(i) = b(i) - constant_term;
    }
    return createBinding(make_shared<LinearEqualityConstraint>(A, beq), vars);
}

// Binding<QuadraticConstraint> ParseQuadraticConstraint(
//        const symbolic::Expression& e, double lower_bound, double upper_bound,
//        std::optional<QuadraticConstraint::HessianType> hessian_type) {
//    // First build an Eigen vector that contains all the bound variables.
//    auto p = symbolic::extractVariablesFromExpression(e);
//    const auto& vars_vec = p.first;
//    const auto& map_var_to_index = p.second;
//
//    // Now decompose the expression into coefficients and monomials.
//    const symbolic::Polynomial poly{e};
//
//    Eigen::MatrixXd Q(vars_vec.size(), vars_vec.size());
//    Eigen::VectorXd b(vars_vec.size());
//    double constant_term;
//    // Decompose the polynomial as 0.5xᵀQx + bᵀx + k.
//    symbolic::DecomposeQuadraticPolynomial(poly, map_var_to_index, &Q, &b,
//                                           &constant_term);
//    // The constraint to be imposed is
//    // lb - k ≤ 0.5 xᵀQx + bᵀx ≤ ub - k
//    return CreateBinding(make_shared<QuadraticConstraint>(
//                                 Q, b, lower_bound - constant_term,
//                                 upper_bound - constant_term, hessian_type),
//                         vars_vec);
//}

} // namespace vernon
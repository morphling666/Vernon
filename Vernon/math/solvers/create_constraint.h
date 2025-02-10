//
// Created by teh on 11/8/2024.
//

#ifndef VERNON_CREATE_CONSTRAINT_H
#define VERNON_CREATE_CONSTRAINT_H

#pragma once

#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include "binding.h"
#include "constraint.h"
#include "math/solvers/decompose.h"
#include "math/symbolic/expression.h"

/// The empty column vector (zero rows, one column), templated on scalar type.
template <typename Scalar> using Vector0 = Eigen::Matrix<Scalar, 0, 1>;

/// A column vector of size 1 (that is, a scalar), templated on scalar type.
template <typename Scalar> using Vector1 = Eigen::Matrix<Scalar, 1, 1>;

/// A column vector of size 1 of doubles.
using Vector1d = Eigen::Matrix<double, 1, 1>;

/**
 * The resulting constraint may be a BoundingBoxConstraint, LinearConstraint,
 * LinearEqualityConstraint, or ExpressionConstraint, depending on the
 * arguments. Constraints of the form x == 1 (which could be created as a
 * BoundingBoxConstraint or LinearEqualityConstraint) will be
 * constructed as a LinearEqualityConstraint.
 */
[[nodiscard]] Binding<Constraint> ParseConstraint(const Eigen::Ref<const VectorX<Vernon::Symbolic::Expression>> &v,
                                                  const Eigen::Ref<const Eigen::VectorXd> &lb,
                                                  const Eigen::Ref<const Eigen::VectorXd> &ub);

/*
 * Assist MathematicalProgram::AddLinearConstraint(...).
 */
[[nodiscard]] inline Binding<Constraint> ParseConstraint(const Vernon::Symbolic::Expression &e, const double lb,
                                                         const double ub) {
    return ParseConstraint(Vector1<Vernon::Symbolic::Expression>(e), Vector1<double>(lb), Vector1<double>(ub));
}

/**
 * Parses the constraint lb <= e <= ub to linear constraint types, including
 * BoundingBoxConstraint, LinearEqualityConstraint, and LinearConstraint. If @p
 * e is not a linear expression, then returns a null pointer.
 * If the constraint lb <= e <= ub can be parsed as a BoundingBoxConstraint,
 * then we return a BoundingBoxConstraint pointer. For example, the constraint
 * 1 <= 2 * x + 3 <= 4 is equivalent to the bounding box constraint -1 <= x <=
 * 0.5. Hence we will return the BoundingBoxConstraint in this case.
 */
//[[nodiscard]] std::unique_ptr<Binding<Constraint>> MaybeParseLinearConstraint(
//        const symbolic::Expression& e, double lb, double ub);

/*
 * Assist functionality for ParseLinearEqualityConstraint(...).
 */
[[nodiscard]] Binding<LinearEqualityConstraint>
DoParseLinearEqualityConstraint(const Eigen::Ref<const VectorX<Vernon::Symbolic::Expression>> &v,
                                const Eigen::Ref<const Eigen::VectorXd> &b);

/*
 * Assist MathematicalProgram::AddLinearEqualityConstraint(...).
 */
inline Binding<LinearEqualityConstraint>
ParseLinearEqualityConstraint(const Eigen::Ref<const VectorX<Vernon::Symbolic::Expression>> &e,
                              const Eigen::Ref<const Eigen::VectorXd> &b) {
    return DoParseLinearEqualityConstraint(VectorX<Vernon::Symbolic::Expression>(e), Eigen::VectorXd(b));
}

#endif // VERNON_CREATE_CONSTRAINT_H

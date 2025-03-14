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

namespace vernon {
/**
 * The resulting constraint may be a BoundingBoxConstraint, LinearConstraint,
 * LinearEqualityConstraint, or ExpressionConstraint, depending on the
 * arguments. Constraints of the form x == 1 (which could be created as a
 * BoundingBoxConstraint or LinearEqualityConstraint) will be
 * constructed as a LinearEqualityConstraint.
 */
[[nodiscard]] Binding<Constraint> ParseConstraint(const Eigen::Ref<const VectorX<vernon::symbolic::Expression>> &v,
                                                  const Eigen::Ref<const Eigen::VectorXd> &lb,
                                                  const Eigen::Ref<const Eigen::VectorXd> &ub);

/*
 * Assist MathematicalProgram::AddLinearConstraint(...).
 */
[[nodiscard]] inline Binding<Constraint> ParseConstraint(const vernon::symbolic::Expression &e, const double lb,
                                                         const double ub) {
    return ParseConstraint(Vector1<vernon::symbolic::Expression>(e), Vector1<double>(lb), Vector1<double>(ub));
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
DoParseLinearEqualityConstraint(const Eigen::Ref<const VectorX<vernon::symbolic::Expression>> &v,
                                const Eigen::Ref<const Eigen::VectorXd> &b);

/*
 * Assist MathematicalProgram::AddLinearEqualityConstraint(...).
 */
inline Binding<LinearEqualityConstraint>
ParseLinearEqualityConstraint(const Eigen::Ref<const VectorX<vernon::symbolic::Expression>> &e,
                              const Eigen::Ref<const Eigen::VectorXd> &b) {
    return DoParseLinearEqualityConstraint(VectorX<vernon::symbolic::Expression>(e), Eigen::VectorXd(b));
}

} // namespace vernon

#endif // VERNON_CREATE_CONSTRAINT_H

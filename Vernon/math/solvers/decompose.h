//
// Created by teh on 11/9/2024.
//

#ifndef VERNON_DECOMPOSE_H
#define VERNON_DECOMPOSE_H

#pragma once

#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>

#include "math/eigen_type.h"
#include "math/symbolic/symbolic.h"

namespace vernon {

using Expression = symbolic::Expression;
using Symbol = symbolic::Symbol;

/** Given an expression `e`, extracts all variables inside `e`.

@param[in] e A symbolic expression. @retval pair pair.first is the variables in
`e`. pair.second is the mapping from the variable ID to the index in
pair.first, such that pair.second[pair.first(i).getId()] = i */
std::pair<VectorX<Symbol>, std::unordered_map<Symbol::Id, int>> extractVariablesFromExpression(const Expression &e);

/**
 * Overloads extractVariablesFromExpression but with a vector of expressions.
 */
std::pair<VectorX<Symbol>, std::unordered_map<Symbol::Id, int>>
extractVariablesFromExpression(const Eigen::Ref<const VectorX<Expression>> &expressions);

/** Given a vector of affine expressions v, decompose it to \f$ v = A vars + b
\f$

@param[in] v A vector of affine expressions
@param[out] A The matrix containing the linear coefficients.
@param[out] b The vector containing all the constant terms.
@param[out] vars All variables.

@throws std::exception if the input expressions are not affine.
*/
void decomposeAffineExpressions(const Eigen::Ref<const VectorX<Expression>> &v, Eigen::MatrixXd *A, Eigen::VectorXd *b,
                                VectorX<Symbol> *vars);

/** Decomposes an affine combination @p e = c0 + c1 * v1 + ... cn * vn into the
following:

     constant term      : c0
     coefficient vector : [c1, ..., cn]
     variable vector    : [v1, ..., vn]

Then, it extracts the coefficient and the constant term. A map from variable ID
to int, @p map_var_to_index, is used to decide a variable's index in a linear
combination.

\pre
1. @c coeffs is a row vector of double, whose length matches with the size of
   @c map_var_to_index.
2. e.is_polynomial() is true.
3. e is an affine expression.
4. all values in `map_var_to_index` should be in the range [0,
map_var_to_index.size())

@param[in] e The symbolic affine expression
@param[in] map_var_to_index A mapping from variable ID to variable index, such
that map_var_to_index[vi.get_ID()] = i.
@param[out] coeffs A row vector. coeffs(i) = ci.
@param[out] constant_term c0 in the equation above.
@return num_variable. Number of variables in the expression. 2 * x(0) + 3 has 1
variable; 2 * x(0) + 3 * x(1) - 2 * x(0) has 1 variable, since the x(0) term
cancels.

@throws std::exception if the input expression is not affine.
*/
int decomposeAffineExpression(const Expression &e, const std::unordered_map<Symbol::Id, int> &map_var_to_index,
                              EigenPtr<Eigen::RowVectorXd> coeffs, double *constant_term);

} // namespace vernon

#endif // VERNON_DECOMPOSE_H
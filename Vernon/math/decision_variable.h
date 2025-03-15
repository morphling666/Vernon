//
// Created by teh on 11/2/2024.
//

#ifndef VERNON_DECISION_VARIABLE_H
#define VERNON_DECISION_VARIABLE_H

#pragma once

#include <Eigen/Core>
#include <list>

#include "math/symbolic/expression.h"

namespace vernon {

using DecisionVariable = symbolic::Symbol;

template <int rows, int cols> using MatrixDecisionVariable = Eigen::Matrix<DecisionVariable, rows, cols>;
template <int rows> using VectorDecisionVariable = MatrixDecisionVariable<rows, 1>;
using MatrixXDecisionVariable = MatrixDecisionVariable<Eigen::Dynamic, Eigen::Dynamic>;
using VectorXDecisionVariable = VectorDecisionVariable<Eigen::Dynamic>;

using VariableRefList = std::list<Eigen::Ref<const VectorXDecisionVariable>>;

/**
 * Concatenates each element in \p var_list into a single Eigen vector of
 * decision variables, returns this concatenated vector.
 */
[[nodiscard]] VectorXDecisionVariable concatenateVariableRefList(const VariableRefList &var_list);

} // namespace vernon

#endif // VERNON_DECISION_VARIABLE_H

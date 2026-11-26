#ifndef VERNON_DECISION_VARIABLE_H
#define VERNON_DECISION_VARIABLE_H

#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <list>
#include <memory>
#include <ostream>
#include <string>

namespace vernon {

/**
 * A named handle of one optimization variable. Identity is the id, which is unique per construction
 * within the process, so two variables with the same name stay distinct. A default-constructed
 * variable is a dummy with id 0 and never belongs to a program.
 */
class DecisionVariable {
public:
    using Id = uint64_t;
    enum class Type : uint8_t {
        Continuous, ///< Takes a `double` value.
        Integer,    ///< Takes an `int` value.
        Binary,     ///< Takes an integer value from {0, 1}.
    };

    DecisionVariable() = default;
    explicit DecisionVariable(std::string name, Type type = Type::Continuous);

    [[nodiscard]] Id getId() const { return id_; }
    [[nodiscard]] Type getType() const { return type_; }
    [[nodiscard]] const std::string &name() const;
    [[nodiscard]] bool isDummy() const { return id_ == 0; }
    [[nodiscard]] bool equalTo(const DecisionVariable &v) const { return id_ == v.id_; }

private:
    Id id_{0};
    Type type_{Type::Continuous};
    // Shared so that copying Eigen matrices of variables does not copy strings.
    std::shared_ptr<const std::string> name_;
};

std::ostream &operator<<(std::ostream &os, const DecisionVariable &var);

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

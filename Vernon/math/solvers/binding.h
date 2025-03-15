//
// Created by teh on 11/2/2024.
//

#ifndef VERNON_BINDING_H
#define VERNON_BINDING_H

#pragma once

#include <Eigen/Eigen>
#include <cstdint>
#include <memory>
#include <ostream>
#include <sstream>
#include <string>
#include <utility>

#include "math/decision_variable.h"
#include "math/symbolic/expression.h"

namespace vernon {

/// \brief A binding on constraint type C is a mapping of the decision variables onto the inputs of C.
/// This allows the constraint to operate on a vector made up of different elements of the decision variables.
template <typename C> class Binding {
public:
    Binding() = default;

    Binding(const std::shared_ptr<C> &c, const Eigen::Ref<const VectorXDecisionVariable> &v) : evaluator_(c), vars_(v) {
        assert(c->num_vars() == v.rows() || c->num_vars() == Eigen::Dynamic);
    }

    /// \brief Concatenates each VectorDecisionVariable object in \param v into a single column vector,
    /// binds this column vector of decision variables with the constraint \param c.
    Binding(const std::shared_ptr<C> &c, const VariableRefList &v) : evaluator_(c) {
        vars_ = concatenateVariableRefList(v);
        assert(c->num_vars() == vars_.rows() || c->num_vars() == Eigen::Dynamic);
    }

    template <typename U>
    Binding(const Binding<U> &b,
            typename std::enable_if_t<std::is_convertible_v<std::shared_ptr<U>, std::shared_ptr<C>>> * = nullptr)
        : Binding(b.evaluator(), b.variables()) {}

    [[nodiscard]] const std::shared_ptr<C> &evaluator() const { return evaluator_; }

    [[nodiscard]] const VectorXDecisionVariable &variables() const { return vars_; }

    /// \brief Returns true if the given \param var is included in this Binding.
    [[nodiscard]] bool containsVariable(const vernon::symbolic::Symbol &var) const {
        for (int i = 0; i < vars_.rows(); ++i) {
            if (vars_(i).equal_to(var)) {
                return true;
            }
        }
        return false;
    }

    /// \brief Returns the number of variables associated with this evaluator.
    [[nodiscard]] size_t getNumElements() const {
        // TODO: assumes that no index appears more than once in the
        // view, which is nowhere asserted (but seems assumed elsewhere).
        return vars_.size();
    }

    /// \brief Returns string representation of Binding.
    [[nodiscard]] std::string to_string() const {
        std::ostringstream os;
        os << *this;
        return os.str();
    }

    /// \brief Compare two bindings based on their evaluator pointers and the bound variables.
    [[nodiscard]] bool operator==(const Binding<C> &other) const {
        if (this->evaluator().get() != other.evaluator().get()) {
            return false;
        }
        if (vars_.rows() != other.vars_.rows()) {
            return false;
        }
        for (int i = 0; i < vars_.rows(); ++i) {
            if (!vars_(i).equal_to(other.vars_(i))) {
                return false;
            }
        }
        return true;
    }

    [[nodiscard]] bool operator!=(const Binding<C> &other) const { return !((*this) == (other)); }

private:
    std::shared_ptr<C> evaluator_;
    VectorXDecisionVariable vars_;
};

/// \brief Create binding, inferring the type from the provided pointer.
/// \tparam C: Cost or Constraint type to be bound. note Since this forwards arguments,
///            this will not be usable with `std::intializer_list`.
template <typename C, typename... Args>
[[nodiscard]] Binding<C> createBinding(const std::shared_ptr<C> &c, Args &&...args) {
    return Binding<C>(c, std::forward<Args>(args)...);
}

template <typename To, typename From> [[nodiscard]] Binding<To> bindingDynamicCast(const Binding<From> &binding) {
    auto constraint = std::dynamic_pointer_cast<To>(binding.evaluator());
    assert(constraint != nullptr);
    return Binding<To>(constraint, binding.variables());
}

} // namespace vernon

#endif // VERNON_BINDING_H

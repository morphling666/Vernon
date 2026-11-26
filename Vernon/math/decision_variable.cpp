#include "decision_variable.h"

#include <atomic>

namespace vernon {

namespace {
std::atomic<DecisionVariable::Id> next_variable_id{1};
} // namespace

DecisionVariable::DecisionVariable(std::string name, Type type)
    : id_(next_variable_id.fetch_add(1, std::memory_order_relaxed)), type_(type),
      name_(std::make_shared<const std::string>(std::move(name))) {}

const std::string &DecisionVariable::name() const {
    static const std::string dummy = "<dummy>";
    return name_ ? *name_ : dummy;
}

std::ostream &operator<<(std::ostream &os, const DecisionVariable &var) { return os << var.name(); }

VectorXDecisionVariable concatenateVariableRefList(const VariableRefList &var_list) {
    int dim = 0;
    for (const auto &var : var_list) {
        dim += var.size();
    }
    VectorXDecisionVariable stacked_var(dim);
    int var_count = 0;
    for (const auto &var : var_list) {
        stacked_var.segment(var_count, var.rows()) = var;
        var_count += var.rows();
    }
    return stacked_var;
}

} // namespace vernon
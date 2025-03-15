//
// Created by teh on 11/2/2024.
//

#include "decision_variable.h"

namespace vernon {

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
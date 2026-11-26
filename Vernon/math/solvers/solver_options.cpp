#include "solver_options.h"

#include <utility>

namespace vernon {

void SolverOptions::setOption(const SolverId &solver_id, const std::string &solver_option, OptionValue option_value) {
    solver_options_[solver_id][solver_option] = std::move(option_value);
}

const std::unordered_map<std::string, SolverOptions::OptionValue> &
SolverOptions::getOptions(const SolverId &solver_id) const {
    static const std::unordered_map<std::string, OptionValue> empty;
    auto it = solver_options_.find(solver_id);
    return it != solver_options_.end() ? it->second : empty;
}

void SolverOptions::merge(const SolverOptions &other) {
    for (const auto &[id, options] : other.solver_options_) {
        auto &mine = solver_options_[id];
        for (const auto &option : options) {
            mine.insert(option);
        }
    }
}

} // namespace vernon

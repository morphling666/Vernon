#ifndef VERNON_SOLVER_OPTIONS_H
#define VERNON_SOLVER_OPTIONS_H

#pragma once

#include <string>
#include <unordered_map>
#include <variant>

#include "solver_id.h"

namespace vernon {

/** Per-solver option values keyed by name. Keys are not validated here; each solver documents the keys it reads
(OsqpSolver for convex QP/LP, InteriorPointSolver for smooth nonlinear programs) and ignores the rest. */
class SolverOptions {
public:
    using OptionValue = std::variant<double, int, std::string>;

    void setOption(const SolverId &solver_id, const std::string &solver_option, OptionValue option_value);

    /// Options set for `solver_id`; empty when none were set.
    const std::unordered_map<std::string, OptionValue> &getOptions(const SolverId &solver_id) const;

    /// Adds the options of `other` that `this` does not define; on conflicts `this` wins.
    void merge(const SolverOptions &other);

    bool operator==(const SolverOptions &other) const { return solver_options_ == other.solver_options_; }
    bool operator!=(const SolverOptions &other) const { return !(*this == other); }

private:
    std::unordered_map<SolverId, std::unordered_map<std::string, OptionValue>> solver_options_;
};

} // namespace vernon

#endif // VERNON_SOLVER_OPTIONS_H

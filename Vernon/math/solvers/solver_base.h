#ifndef VERNON_SOLVER_BASE_H
#define VERNON_SOLVER_BASE_H

#pragma once

#include <functional>
#include <optional>

#include <Eigen/Core>

#include "math/optimization/mathematical_program.h"
#include "math/optimization/mathematical_program_result.h"
#include "solver_id.h"
#include "solver_options.h"

namespace vernon {

/// Base of the solvers: checks availability and the initial guess, merges options, then calls solveImpl().
class SolverBase {
public:
    virtual ~SolverBase();

    /// Solves `prog` from `initial_guess` (default: prog.initial_guess()). Options in `solver_options` take
    /// precedence over the ones stored in the program.
    MathematicalProgramResult solve(const MathematicalProgram &prog,
                                    const std::optional<Eigen::VectorXd> &initial_guess = std::nullopt,
                                    const std::optional<SolverOptions> &solver_options = std::nullopt) const;

    void solve(const MathematicalProgram &prog, const std::optional<Eigen::VectorXd> &initial_guess,
               const std::optional<SolverOptions> &solver_options, MathematicalProgramResult *result) const;

    bool available() const;
    SolverId solver_id() const { return solver_id_; }

protected:
    SolverBase(const SolverId &id, std::function<bool()> available);

    /// Called with the result's solver id and variable index already set, and with options and initial guess
    /// already merged; implementations must not read prog.solver_options() or prog.initial_guess().
    virtual void solveImpl(const MathematicalProgram &prog, const Eigen::VectorXd &initial_guess,
                           const SolverOptions *options, MathematicalProgramResult *result) const = 0;

private:
    SolverId solver_id_;
    std::function<bool()> default_available_;
};

} // namespace vernon

#endif // VERNON_SOLVER_BASE_H

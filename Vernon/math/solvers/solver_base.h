//
// Created by teh on 11/17/2024.
//

#ifndef VERNON_SOLVER_BASE_H
#define VERNON_SOLVER_BASE_H

#pragma once

#include <functional>
#include <optional>
#include <string>

#include <Eigen/Core>

#include "math/optimization/mathematical_program.h"
#include "math/optimization/mathematical_program_result.h"
#include "solver_id.h"
#include "solver_options.h"

namespace vernon {

/// \brief Abstract base class used by implementations of individual solvers.
class SolverBase {
public:
    ~SolverBase();

    /** Like SolverInterface::Solve(), but the result is a return value instead of
    an output argument. */
    MathematicalProgramResult solve(const MathematicalProgram &prog,
                                    const std::optional<Eigen::VectorXd> &initial_guess = std::nullopt,
                                    const std::optional<SolverOptions> &solver_options = std::nullopt) const;

    // Implement the SolverInterface methods.
    void solve(const MathematicalProgram &, const std::optional<Eigen::VectorXd> &,
               const std::optional<SolverOptions> &, MathematicalProgramResult *) const;
    bool available() const;
    SolverId solver_id() const { return solver_id_; }

protected:
    /** Constructs a SolverBase with the given default implementations of the
    solver_id(), available(), enabled(), AreProgramAttributesSatisfied(), and
    ExplainUnsatisfiedProgramAttributes() methods. Typically, the subclass will
    simply pass the address of its static method, e.g., `&available`, for these
    functors. Any of the functors can be nullptr, in which case the subclass must
    override the matching virtual method instead, except for `explain_unsatisfied`
    which already has a default implementation. */
    SolverBase(const SolverId &id, std::function<bool()> available);

    /** Hook for subclasses to implement Solve. Prior to the SolverBase's call to
    this method, the solver's availability and capabilities vs the program
    attributes have already been checked, and the result's set_solver_id() and
    set_decision_variable_index() have already been set. The options and initial
    guess are already merged, i.e., the DoSolve implementation should ignore
    prog's solver options and prog's initial guess. */
    // virtual void DoSolve(const MathematicalProgram& prog,
    //                     const Eigen::VectorXd& initial_guess,
    //                     const SolverOptions& merged_options,
    //                     MathematicalProgramResult* result) const;

    /** (Internal use only) Like DoSolve() but using SpecificOptions instead of
    SolverOptions. The "2" here means "version 2", to help disabiguate various
    DoSolve overloads.

    By default, DoSolve() will delegate to DoSolve2() and DoSolve2() will throw.
    Subclasses should override exactly one of the various DoSolver methods.
    Solvers wrapped inside Drake should override DoSolve2(); solvers wrapped in
    downstream projects must override DoSolve() since this function is marked as
    internal use only. */
    virtual void solveImpl(const MathematicalProgram &prog, const Eigen::VectorXd &initial_guess,
                           const SolverOptions *options, MathematicalProgramResult *result) const;

private:
    SolverId solver_id_;
    std::function<bool()> default_available_;
};

} // namespace vernon

#endif // VERNON_SOLVER_BASE_H

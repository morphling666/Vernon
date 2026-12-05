#include "solver_base.h"

#include <utility>

#include "utils/format.hpp"

namespace vernon {

SolverBase::SolverBase(const SolverId &id, std::function<bool()> available)
    : solver_id_(id), default_available_(std::move(available)) {}

SolverBase::~SolverBase() = default;

MathematicalProgramResult SolverBase::solve(const MathematicalProgram &prog,
                                            const std::optional<Eigen::VectorXd> &initial_guess,
                                            const std::optional<SolverOptions> &solver_options) const {
    MathematicalProgramResult result;
    solve(prog, initial_guess, solver_options, &result);
    return result;
}

void SolverBase::solve(const MathematicalProgram &prog, const std::optional<Eigen::VectorXd> &initial_guess,
                       const std::optional<SolverOptions> &solver_options, MathematicalProgramResult *result) const {
    *result = {};
    VERNON_EXPECT(available(), "Solver {} is not available.", solver_id_.name());
    result->set_solver_id(solver_id());
    result->set_decision_variable_index(prog.decision_variable_index());
    const Eigen::VectorXd &x_init = initial_guess ? *initial_guess : prog.initial_guess();
    VERNON_EXPECT(x_init.rows() == prog.num_vars(), "Solve expects initial guess of size {}, got {}.", prog.num_vars(),
                  x_init.rows());
    if (!solver_options) {
        solveImpl(prog, x_init, &prog.solver_options(), result);
    } else {
        SolverOptions merged_options = *solver_options;
        merged_options.merge(prog.solver_options());
        solveImpl(prog, x_init, &merged_options, result);
    }
}

bool SolverBase::available() const { return default_available_(); }

} // namespace vernon

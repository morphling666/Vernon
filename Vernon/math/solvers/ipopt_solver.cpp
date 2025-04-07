#include "ipopt_solver.h"

namespace vernon {

IpoptSolver::IpoptSolver() : SolverBase(id(), &is_available) {}
IpoptSolver::~IpoptSolver() {}

SolverOptions IpoptSolver::defaultOptions() {
    SolverId solver_id = id();
    SolverOptions solver_options;
    // tolerance of convergence
    solver_options.setOption(solver_id, "tol", 1e-7);
    solver_options.setOption(solver_id, "max_iter", 100);
    return solver_options;
}

SolverId IpoptSolver::id() {
    static const SolverId singleton("Ipopt");
    return singleton;
}

bool IpoptSolver::is_available() { return true; }

void IpoptSolver::solveImpl(const MathematicalProgram &prog, const Eigen::VectorXd &initial_guess,
                            const SolverOptions *options, MathematicalProgramResult *result) const {}

} // namespace vernon
//
// Created by xinyuy on 3/23/2025.
//

#ifndef VERNON_IPOPT_SOLVER_H
#define VERNON_IPOPT_SOLVER_H

#include "math/autodiff_gradient.h"
#include "math/solvers/binding.h"
#include "math/solvers/solver_base.h"
#include "robotics/planning/mathematical_program.h"
#include "robotics/planning/mathematical_program_result.h"
#include <Eigen/Eigen>
#include <coin-or/IpIpoptApplication.hpp>
#include <coin-or/IpSolveStatistics.hpp>

namespace vernon {

struct IpoptSolverDetails {
    int status{};
};

class IpoptSolver final : public SolverBase {
public:
    /// Type of details stored in MathematicalProgramResult.
    using Details = IpoptSolverDetails;

    IpoptSolver();
    ~IpoptSolver();

    /** The key name for the string-valued algorithm. */
    static SolverOptions defaultOptions();

    static SolverId id();

    static bool is_available();

private:
    void solveImpl(const MathematicalProgram &, const Eigen::VectorXd &, const SolverOptions *,
                   MathematicalProgramResult *) const;
};

} // namespace vernon

#endif // VERNON_NLOPT_SOLVER_H
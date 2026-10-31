//
// Created by teh on 10/28/2024.
//

#ifndef VERNON_NLOPT_SOLVER_H
#define VERNON_NLOPT_SOLVER_H

#include "math/autodiff_gradient.h"
#include "math/optimization/mathematical_program.h"
#include "math/optimization/mathematical_program_result.h"
#include "math/solvers/binding.h"
#include "math/solvers/solver_base.h"
#include "nlopt.hpp"
#include <Eigen/Eigen>

namespace vernon {

struct NloptSolverDetails {
    /// The return status of NLopt solver. Please refer to
    /// https://nlopt.readthedocs.io/en/latest/NLopt_Reference/#return-values.
    int status{};
};

class NloptSolver final : public SolverBase {
public:
    /// Type of details stored in MathematicalProgramResult.
    using Details = NloptSolverDetails;

    NloptSolver();
    ~NloptSolver();

    /** The key name for the string-valued algorithm. */
    static std::string algorithmName();

    static SolverId id();

    static bool is_available();

private:
    void solveImpl(const MathematicalProgram &, const Eigen::VectorXd &, const SolverOptions *,
                   MathematicalProgramResult *) const;
};

} // namespace vernon

#endif // VERNON_NLOPT_SOLVER_H

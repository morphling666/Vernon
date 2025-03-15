//
// Created by teh on 11/17/2024.
//
#include "solver_base.h"

#include <limits>
#include <utility>

namespace vernon {

SolverBase::SolverBase(const SolverId &id, std::function<bool()> available)
    : solver_id_(id), default_available_(std::move(available)) {}

SolverBase::~SolverBase() = default;

MathematicalProgramResult SolverBase::solve(const MathematicalProgram &prog,
                                            const std::optional<Eigen::VectorXd> &initial_guess,
                                            const std::optional<SolverOptions> &solver_options) const {
    MathematicalProgramResult result;
    this->solve(prog, initial_guess, solver_options, &result);
    return result;
}

// Function to extract and shorten type name (removes namespaces)
std::string ShortName(const SolverBase &solver) {
    // Get the type name using typeid
    const std::string type_name = typeid(solver).name();

    // Find the last scope separator (e.g., "::" for namespaces) and get the substring after it
    auto pos = type_name.rfind("::");
    if (pos != std::string::npos) {
        return type_name.substr(pos + 2); // Return substring after "::"
    } else {
        return type_name; // No namespace, return the name as is
    }
}

void SolverBase::solve(const MathematicalProgram &prog, const std::optional<Eigen::VectorXd> &initial_guess,
                       const std::optional<SolverOptions> &solver_options, MathematicalProgramResult *result) const {
    *result = {};
    if (!available()) {
        const std::string name = ShortName(*this);
        throw std::invalid_argument(name + " cannot Solve because " + name + "::available() is false, i.e., " + name +
                                    " has not been compiled as part of this binary. " + "Refer to the " + name +
                                    " class overview documentation for how to compile it.");
    }
    result->set_solver_id(solver_id());
    result->set_decision_variable_index(prog.decision_variable_index());
    const Eigen::VectorXd &x_init = initial_guess ? *initial_guess : prog.initial_guess();
    if (x_init.rows() != prog.num_vars()) {
        throw std::invalid_argument("Solve expects initial guess of size " + std::to_string(prog.num_vars()) +
                                    ", got " + std::to_string(x_init.rows()) + ".");
    }
    if (!solver_options) {
        solveImpl(prog, x_init, &prog.solver_options(), result);
    } else {
        SolverOptions merged_options = *solver_options;
        merged_options.merge(prog.solver_options());
        solveImpl(prog, x_init, &merged_options, result);
    }
}

bool SolverBase::available() const { return default_available_(); }

// void SolverBase::DoSolve(const MathematicalProgram& prog,
//                         const Eigen::VectorXd& initial_guess,
//                         const SolverOptions& merged_options,
//                         MathematicalProgramResult* result) const {
//    SolverOptions mutable_copy = merged_options;
//    DoSolve2(prog, initial_guess, &mutable_copy, result);
//}

void SolverBase::solveImpl(const MathematicalProgram &, const Eigen::VectorXd &, const SolverOptions *,
                           MathematicalProgramResult *) const {
    throw std::logic_error(ShortName(*this) + " failed to override any DoSolve method");
}

} // namespace vernon
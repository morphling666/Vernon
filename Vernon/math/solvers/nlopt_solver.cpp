//
// Created by teh on 10/28/2024.
//

#include <algorithm>
#include <iostream>
#include <limits>
#include <list>
#include <set>
#include <stdexcept>
#include <unordered_map>
#include <vector>

#include "nlopt_solver.h"

NloptSolver::NloptSolver() : SolverBase(id(), &is_available) {}

NloptSolver::~NloptSolver() = default;

// Assuming SolverId is a class or type that can be constructed with a string
SolverId NloptSolver::id() {
    static const SolverId singleton("NLopt");
    return singleton;
}

bool NloptSolver::is_available() { return true; }

std::string NloptSolver::AlgorithmName() { return "algorithm"; }

struct KnownOptions {
    std::string algorithm{"LD_SLSQP"};
    double constraint_tol{1e-6};
    double xtol_rel{1e-6};
    double xtol_abs{1e-6};
    int max_eval{1000};
};

/// Structure to marshall data into the NLopt callback functions,
/// which take only a single pointer argument.
struct WrappedConstraint {
    WrappedConstraint(const Constraint *constraint_in, const VectorXDecisionVariable *vars_in,
                      const MathematicalProgram *prog_in)
        : constraint(constraint_in), vars(vars_in), prog(prog_in), force_bounds(false), force_upper(false) {}

    const Constraint *constraint;
    const VectorXDecisionVariable *vars;
    const MathematicalProgram *prog;
    bool force_bounds; ///< force usage of only upper or lower bounds
    bool force_upper;  ///< Only used if force_bounds is set.  Selects
    ///< which bounds are being tested (lower bound
    ///< vs. upper bound).
    std::set<size_t> active_constraints;
};

nlopt::algorithm ParseNloptAlgorithm(const std::string &algorithm_string) {
    // Fast path for our default value.
    if (algorithm_string == "LD_SLSQP") {
        return nlopt::algorithm::LD_SLSQP;
    }

    // Otherwise, scan for a match.
    for (int i = 0; i < nlopt::algorithm::NUM_ALGORITHMS; ++i) {
        auto c_enum = static_cast<nlopt_algorithm>(i);
        auto cxx_enum = static_cast<nlopt::algorithm>(i);
        if (algorithm_string == nlopt_algorithm_to_string(c_enum)) {
            return cxx_enum;
        }
    }

    // No match; throw a nice error message.
    std::vector<std::string> known;
    for (int i = 0; i < nlopt::algorithm::NUM_ALGORITHMS; ++i) {
        auto c_enum = static_cast<nlopt_algorithm>(i);
        known.push_back(nlopt_algorithm_to_string(c_enum));
    }

    // Create a comma-separated list of known algorithms
    std::string known_list;
    for (size_t i = 0; i < known.size(); ++i) {
        known_list += known[i];
        if (i < known.size() - 1) {
            known_list += ", ";
        }
    }

    // Construct and throw the error message
    throw std::logic_error("Unknown NLopt algorithm " + algorithm_string + "; valid choices are: " + known_list);
}

Eigen::VectorXd MakeEigenVector(const std::vector<double> &x) {
    Eigen::VectorXd xvec(x.size());
    for (size_t i = 0; i < x.size(); i++) {
        xvec[i] = x[i];
    }
    return xvec;
}

AutoDiffVecXd MakeInputAutoDiffVec(const MathematicalProgram &prog, const Eigen::VectorXd &xvec,
                                   const VectorXDecisionVariable &vars) {
    const int num_vars = vars.rows();

    auto tx = InitializeAutoDiff(xvec);
    AutoDiffVecXd this_x(num_vars);

    for (int i = 0; i < num_vars; ++i) {
        this_x(i) = tx(prog.FindDecisionVariableIndex(vars(i)));
    }

    return this_x;
}

// This function meets the signature requirements for nlopt::vfunc as
// described in
// http://ab-initio.mit.edu/wiki/index.php/NLopt_C-plus-plus_Reference#Objective_function
// Note : NLopt uses the term "Objective" which corresponds to the Drake usage
// of "Cost".
// TODO(#2274) Fix NOLINTNEXTLINE(runtime/references).
double EvaluateCosts(const std::vector<double> &x, std::vector<double> &grad, void *f_data) {
    const MathematicalProgram *prog = reinterpret_cast<const MathematicalProgram *>(f_data);

    double cost = 0;
    Eigen::VectorXd xvec = MakeEigenVector(x);

    // prog->EvalVisualizationCallbacks(xvec);

    auto tx = InitializeAutoDiff(xvec);
    AutoDiffVecXd ty(1);
    AutoDiffVecXd this_x;

    if (!grad.empty()) {
        grad.assign(grad.size(), 0);
    }

    for (auto const &binding : prog->GetAllCosts()) {
        int num_vars = binding.GetNumElements();
        this_x.resize(num_vars);
        for (int i = 0; i < num_vars; ++i) {
            this_x(i) = tx(prog->FindDecisionVariableIndex(binding.variables()(i)));
        }

        binding.evaluator()->Eval(this_x, &ty);

        cost += ty(0).value();
        if (!grad.empty()) {
            if (ty(0).derivatives().size() > 0) {
                for (int j = 0; j < num_vars; ++j) {
                    const size_t vj_index = prog->FindDecisionVariableIndex(binding.variables()(j));
                    grad[vj_index] += ty(0).derivatives()(vj_index);
                }
            }
        }
    }

    return cost;
}

double ApplyConstraintBounds(double result, double lb, double ub) {
    // NLopt always wants the value of a constraint expressed as
    // f(x) <= 0.
    //
    // For upper bounds rewrite as: f(x) - ub <= 0
    // For lower bounds rewrite as: -f(x) + lb <= 0
    //
    // If both upper and lower bounds are set, default to evaluating the
    // upper bound, and switch to the lower bound only if it's being
    // exceeded.
    //
    // See
    // http://ab-initio.mit.edu/wiki/index.php/NLopt_Reference#Nonlinear_constraints
    // for more detail on how NLopt interprets return values.

    if ((ub != std::numeric_limits<double>::infinity()) && ((result >= lb) || (lb == ub))) {
        result -= ub;
    } else {
        if (lb == -std::numeric_limits<double>::infinity()) {
            throw std::runtime_error("Unable to handle constraint with no bounds.");
        }
        result *= -1;
        result += lb;
    }
    return result;
}

// This function meets the signature of nlopt_mfunc as described in
// http://ab-initio.mit.edu/wiki/index.php/NLopt_Reference#Vector-valued_constraints
void EvaluateVectorConstraint(unsigned m, double *result, unsigned n, const double *x, double *grad, void *f_data) {

    // std::cout<< "EvaluateVectorConstraint called with:" << std::endl;
    // std::cout<< "  Number of constraints (m): " << m << std::endl;
    // std::cout<< "  Number of decision variables (n): " << n << std::endl;
    // std::cout<< "  Current decision variable values (x): ";

    const WrappedConstraint *wrapped = reinterpret_cast<WrappedConstraint *>(f_data);

    Eigen::VectorXd xvec(n);
    for (size_t i = 0; i < n; i++) {
        xvec[i] = x[i];
    }

    // http://ab-initio.mit.edu/wiki/index.php/NLopt_Reference#Vector-valued_constraints
    // explicitly tells us that it's allocated m * n array elements
    // before invoking this function.  It does not seem to have been
    // zeroed, and not all constraints will store gradients for all
    // decision variables (so don't leave junk in the other array
    // elements).
    if (grad) {
        memset(grad, 0, sizeof(double) * m * n);
    }

    const Constraint *c = wrapped->constraint;
    const int num_constraints = c->num_constraints();
    assert(num_constraints >= static_cast<int>(m));
    assert(wrapped->active_constraints.size() == m);

    AutoDiffVecXd ty(num_constraints);
    AutoDiffVecXd this_x = MakeInputAutoDiffVec(*(wrapped->prog), xvec, *(wrapped->vars));
    c->Eval(this_x, &ty);

    const Eigen::VectorXd &lower_bound = c->lower_bound();
    const Eigen::VectorXd &upper_bound = c->upper_bound();
    size_t result_idx = 0;
    for (int i = 0; i < num_constraints; i++) {
        if (wrapped->active_constraints.find(i) == wrapped->active_constraints.end()) {
            continue;
        }
        if (wrapped->force_bounds && wrapped->force_upper &&
            (upper_bound(i) != std::numeric_limits<double>::infinity())) {
            result[result_idx] =
                ApplyConstraintBounds(ty(i).value(), -std::numeric_limits<double>::infinity(), upper_bound(i));
        } else if (wrapped->force_bounds && !wrapped->force_upper &&
                   (lower_bound(i) != -std::numeric_limits<double>::infinity())) {
            result[result_idx] =
                ApplyConstraintBounds(ty(i).value(), lower_bound(i), std::numeric_limits<double>::infinity());
        } else {
            result[result_idx] = ApplyConstraintBounds(ty(i).value(), lower_bound(i), upper_bound(i));
        }
        result_idx++;
        assert(result_idx <= m);
    }

    if (grad) {
        result_idx = 0;
        const int num_v_variable = wrapped->vars->rows();
        std::vector<size_t> v_index(num_v_variable);
        for (int i = 0; i < num_v_variable; ++i) {
            v_index[i] = wrapped->prog->FindDecisionVariableIndex((*wrapped->vars)(i));
        }
        for (int i = 0; i < num_constraints; i++) {
            if (wrapped->active_constraints.find(i) == wrapped->active_constraints.end()) {
                continue;
            }
            double grad_sign = 1;
            if (c->upper_bound()(i) == std::numeric_limits<double>::infinity()) {
                grad_sign = -1;
            } else if (wrapped->force_bounds && !wrapped->force_upper) {
                grad_sign = -1;
            }
            assert(wrapped->vars->cols() == 1);
            if (ty(i).derivatives().size() > 0) {
                for (int j = 0; j < wrapped->vars->rows(); ++j) {
                    grad[(result_idx * n) + v_index[j]] = ty(i).derivatives()(v_index[j]) * grad_sign;
                }
            }
            result_idx++;
            assert(result_idx <= m);
        }
        assert(result_idx == m);
    }
}

template <typename Binding>
bool IsVectorOfConstraintsSatisfiedAtSolution(const MathematicalProgram &prog, const std::vector<Binding> &bindings,
                                              const Eigen::Ref<const Eigen::VectorXd> &decision_variable_values,
                                              double tol) {
    for (const auto &binding : bindings) {
        const Eigen::VectorXd constraint_val = prog.EvalBinding(binding, decision_variable_values);
        const int num_constraint = constraint_val.rows();
        if (((constraint_val - binding.evaluator()->lower_bound()).array() <
             -Eigen::ArrayXd::Constant(num_constraint, tol))
                .any() ||
            ((constraint_val - binding.evaluator()->upper_bound()).array() >
             Eigen::ArrayXd::Constant(num_constraint, tol))
                .any()) {
            return false;
        }
    }
    return true;
}

template <typename C>
void WrapConstraint(const MathematicalProgram &prog, const Binding<C> &binding, double constraint_tol, nlopt::opt *opt,
                    std::list<WrappedConstraint> *wrapped_list) {
    // Version of the wrapped constraint which refers only to equality
    // constraints (if any), and will be used with
    // add_equality_mconstraint.
    WrappedConstraint wrapped_eq(binding.evaluator().get(), &binding.variables(), &prog);

    // Version of the wrapped constraint which refers only to inequality
    // constraints (if any), and will be used with
    // add_equality_mconstraint.
    WrappedConstraint wrapped_in(binding.evaluator().get(), &binding.variables(), &prog);

    bool is_pure_inequality = true;
    const Eigen::VectorXd &lower_bound = binding.evaluator()->lower_bound();
    const Eigen::VectorXd &upper_bound = binding.evaluator()->upper_bound();
    for (size_t i = 0; i < static_cast<size_t>(lower_bound.size()); i++) {
        if (lower_bound(i) == upper_bound(i)) {
            wrapped_eq.active_constraints.insert(i);
        } else {
            if ((lower_bound(i) != -std::numeric_limits<double>::infinity()) &&
                (upper_bound(i) != std::numeric_limits<double>::infinity())) {
                is_pure_inequality = false;
            }
            wrapped_in.active_constraints.insert(i);
        }
    }

    if (wrapped_eq.active_constraints.size()) {
        wrapped_list->push_back(wrapped_eq);
        std::vector<double> tol(wrapped_eq.active_constraints.size(), constraint_tol);
        assert(tol.size() == wrapped_eq.active_constraints.size());
        assert(&wrapped_list->back() != nullptr);
        opt->add_equality_mconstraint(EvaluateVectorConstraint, &wrapped_list->back(), tol);
    }

    if (wrapped_in.active_constraints.size()) {
        std::vector<double> tol(wrapped_in.active_constraints.size(), constraint_tol);
        wrapped_list->push_back(wrapped_in);
        if (is_pure_inequality) {
            opt->add_inequality_mconstraint(EvaluateVectorConstraint, &wrapped_list->back(), tol);
        } else {
            wrapped_list->back().force_bounds = true;
            wrapped_list->back().force_upper = true;
            opt->add_inequality_mconstraint(EvaluateVectorConstraint, &wrapped_list->back(), tol);

            wrapped_list->push_back(wrapped_in);
            wrapped_list->back().force_bounds = true;
            wrapped_list->back().force_upper = false;
            opt->add_inequality_mconstraint(EvaluateVectorConstraint, &wrapped_list->back(), tol);
        }
    }
}

// KnownOptions ParseOptions(SolverOptions& options) {
//    KnownOptions result;
//    options->CopyToSerializableStruct(&result);
//    return result;
//}

KnownOptions ParseOptions(const SolverOptions *options) {
    KnownOptions parsed_options;

    // Retrieve double options
    const auto &double_options = options->GetOptionsDouble(NloptSolver::id());
    if (double_options.find("constraint_tol") != double_options.end()) {
        parsed_options.constraint_tol = double_options.at("constraint_tol");
    }
    if (double_options.find("xtol_rel") != double_options.end()) {
        parsed_options.xtol_rel = double_options.at("xtol_rel");
    }
    if (double_options.find("xtol_abs") != double_options.end()) {
        parsed_options.xtol_abs = double_options.at("xtol_abs");
    }

    // Retrieve integer options
    const auto &int_options = options->GetOptionsInt(NloptSolver::id());
    if (int_options.find("max_eval") != int_options.end()) {
        parsed_options.max_eval = int_options.at("max_eval");
    }

    // Retrieve string options
    const auto &string_options = options->GetOptionsStr(NloptSolver::id());
    if (string_options.find("algorithm") != string_options.end()) {
        parsed_options.algorithm = string_options.at("algorithm");
    }

    return parsed_options;
}

void NloptSolver::DoSolve(const MathematicalProgram &prog, const Eigen::VectorXd &initial_guess,
                          const SolverOptions *options, MathematicalProgramResult *result) const {
    // if (!prog.GetVariableScaling().empty()) {
    //    static const logging::Warn log_once(
    //            "NloptSolver doesn't support the feature of variable scaling.");
    //}
    const KnownOptions parsed_options = ParseOptions(options);
    const double constraint_tol = parsed_options.constraint_tol;

    const int nx = prog.num_vars();

    // Load the algo to use and the size.
    nlopt::opt opt(ParseNloptAlgorithm(parsed_options.algorithm), nx);

    std::vector<double> x(initial_guess.size());
    for (size_t i = 0; i < x.size(); i++) {
        if (!std::isnan(initial_guess[i])) {
            x[i] = initial_guess[i];
        } else {
            x[i] = 0.0;
        }
    }

    std::vector<double> xlow(nx, -std::numeric_limits<double>::infinity());
    std::vector<double> xupp(nx, std::numeric_limits<double>::infinity());

    for (auto const &binding : prog.bounding_box_constraints()) {
        const auto &c = binding.evaluator();
        const auto &lower_bound = c->lower_bound();
        const auto &upper_bound = c->upper_bound();

        for (int k = 0; k < static_cast<int>(binding.GetNumElements()); ++k) {
            const size_t idx = prog.FindDecisionVariableIndex(binding.variables()(k));
            xlow[idx] = std::max(lower_bound(k), xlow[idx]);
            xupp[idx] = std::min(upper_bound(k), xupp[idx]);
            if (x[idx] < xlow[idx]) {
                x[idx] = xlow[idx];
            }
            if (x[idx] > xupp[idx]) {
                x[idx] = xupp[idx];
            }
        }
    }

    opt.set_lower_bounds(xlow);
    opt.set_upper_bounds(xupp);

    opt.set_min_objective(EvaluateCosts, const_cast<MathematicalProgram *>(&prog));

    std::list<WrappedConstraint> wrapped_vector;

    for (const auto &c : prog.generic_constraints()) {
        WrapConstraint(prog, c, constraint_tol, &opt, &wrapped_vector);
    }

    // for (const auto& c : prog.quadratic_constraints()) {
    //    WrapConstraint(prog, c, constraint_tol, &opt, &wrapped_vector);
    //}

    // for (const auto& c : prog.lorentz_cone_constraints()) {
    //    WrapConstraint(prog, c, constraint_tol, &opt, &wrapped_vector);
    //}

    // for (const auto& c : prog.rotated_lorentz_cone_constraints()) {
    //    WrapConstraint(prog, c, constraint_tol, &opt, &wrapped_vector);
    //}

    for (const auto &c : prog.linear_equality_constraints()) {
        WrapConstraint(prog, c, constraint_tol, &opt, &wrapped_vector);
    }

    for (const auto &c : prog.linear_constraints()) {
        WrapConstraint(prog, c, constraint_tol, &opt, &wrapped_vector);
    }

    opt.set_xtol_rel(parsed_options.xtol_rel);
    opt.set_xtol_abs(parsed_options.xtol_abs);
    opt.set_maxeval(parsed_options.max_eval);

    result->set_solution_result(SolutionResult::kSolutionFound);

    // NloptSolverDetails& solver_details =
    //        result->SetSolverDetailsType<NloptSolverDetails>();

    double minf = 0;
    const double kUnboundedTol = -1E30;
    try {
        const nlopt::result nlopt_result = opt.optimize(x, minf);
        // solver_details.status = nlopt_result;
        if (nlopt_result == nlopt::SUCCESS || nlopt_result == nlopt::STOPVAL_REACHED ||
            nlopt_result == nlopt::XTOL_REACHED || nlopt_result == nlopt::FTOL_REACHED ||
            nlopt_result == nlopt::MAXEVAL_REACHED || nlopt_result == nlopt::MAXTIME_REACHED) {
            result->set_x_val(Eigen::Map<Eigen::VectorXd>(x.data(), nx));
        }
        switch (nlopt_result) {
        case nlopt::SUCCESS:
        case nlopt::STOPVAL_REACHED: {
            result->set_solution_result(SolutionResult::kSolutionFound);
            break;
        }
        case nlopt::FTOL_REACHED:
        case nlopt::XTOL_REACHED: {
            // Now check if the constraints are violated.
            bool all_constraints_satisfied = true;
            auto constraint_test = [&prog, constraint_tol, &all_constraints_satisfied, result](auto constraints) {
                all_constraints_satisfied &=
                    IsVectorOfConstraintsSatisfiedAtSolution(prog, constraints, result->get_x_val(), constraint_tol);
            };
            constraint_test(prog.generic_constraints());
            constraint_test(prog.bounding_box_constraints());
            constraint_test(prog.linear_constraints());
            constraint_test(prog.linear_equality_constraints());
            // constraint_test(prog.quadratic_constraints());
            // constraint_test(prog.lorentz_cone_constraints());
            // constraint_test(prog.rotated_lorentz_cone_constraints());

            if (!all_constraints_satisfied) {
                result->set_solution_result(SolutionResult::kInfeasibleConstraints);
            }
            break;
        }
        case nlopt::MAXTIME_REACHED:
        case nlopt::MAXEVAL_REACHED: {
            result->set_solution_result(SolutionResult::kIterationLimit);
            break;
        }
        case nlopt::INVALID_ARGS: {
            result->set_solution_result(SolutionResult::kInvalidInput);
            break;
        }
        case nlopt::ROUNDOFF_LIMITED: {
            if (minf < kUnboundedTol) {
                result->set_solution_result(SolutionResult::kUnbounded);
                minf = -std::numeric_limits<double>::infinity();
            } else {
                result->set_solution_result(SolutionResult::kSolverSpecificError);
            }
            break;
        }
        default: {
            result->set_solution_result(SolutionResult::kSolverSpecificError);
        }
        }
    } catch (std::invalid_argument &) {
        result->set_solution_result(SolutionResult::kInvalidInput);
    } catch (std::bad_alloc &) {
        result->set_solution_result(SolutionResult::kSolverSpecificError);
    } catch (nlopt::roundoff_limited &) {
        if (minf < kUnboundedTol) {
            result->set_solution_result(SolutionResult::kUnbounded);
            minf = MathematicalProgram::kUnboundedCost;
        } else {
            result->set_solution_result(SolutionResult::kSolverSpecificError);
        }
    } catch (nlopt::forced_stop &) {
        result->set_solution_result(SolutionResult::kSolverSpecificError);
    } catch (std::runtime_error &) {
        result->set_solution_result(SolutionResult::kSolverSpecificError);
    }

    result->set_optimal_cost(minf);
}
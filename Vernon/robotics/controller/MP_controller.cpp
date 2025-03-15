//
// Created by teh on 3/8/2025.
//
#include "mp_controller.h"

namespace vernon {

MPController::MPController(int dof, int N, double time_step, physics::MultiBodyAutoDiff *body)
    : dof(dof), N(N), time_step(time_step), body_(body) {

    x = prog.newContinuousVariables(2 * dof, N, "x");
    u = prog.newContinuousVariables(dof, N, "u");

    solver_options.setOption(solver.id(), NloptSolver::algorithmName(), "LD_SLSQP");
}

void MPController::initConstraints(const Eigen::VectorXd &start_state, const Eigen::VectorXd &target_state) {
    // initial guess for x and u for the start and target
    guess_x = Eigen::MatrixXd::Zero(2 * dof, N);
    for (int i = 0; i < 2 * dof; ++i) {
        guess_x.row(i) = Eigen::VectorXd::LinSpaced(N, start_state[i], target_state[i]).transpose();
    }
    prog.setInitialGuess(x, guess_x);
    guess_u = Eigen::MatrixXd::Zero(dof, N);
    prog.setInitialGuess(u, guess_u);

    // range constraint for u
    Eigen::VectorXd lower_bound = Eigen::VectorXd::Constant(dof, -1e12);
    Eigen::VectorXd upper_bound = Eigen::VectorXd::Constant(dof, 1e12);

    // fk constraint and cost function
    for (int i = 0; i < N - 1; i++) {

        auto direct_collocation_constraint = std::make_shared<DirectCollocationConstraint>(body_, 2 * dof, dof);
        direct_collocation_constraint->set_time_step(time_step);
        addDirectCollocationConstraint(direct_collocation_constraint, x.block(0, i + 1, 2 * dof, 1),
                                       x.block(0, i, 2 * dof, 1), u.block(0, i, dof, 1), &prog);

        prog.addBoundingBoxConstraint(lower_bound, upper_bound, u.block(0, i, dof, 1));
        prog.addQuadraticCost(Eigen::Matrix2d::Identity(), Eigen::Vector2d::Zero(), u.block(0, i, dof, 1), true);
        prog.addQuadraticCost(10 * Eigen::Matrix2d::Identity(), Eigen::Vector2d::Zero(), x.block(0, i, dof, 1), true);
    }

    // start and target state constraint
    start_constraint = prog.addBoundingBoxConstraint(start_state, start_state, x.block(0, 0, 2 * dof, 1));
    target_constraint = prog.addBoundingBoxConstraint(target_state, target_state, x.block(0, N - 1, 2 * dof, 1));
}

bool MPController::solve() {
    result = solver.solve(prog, std::nullopt, solver_options);
    if (!result.is_success()) {
        std::cerr << "Solver failed!" << std::endl;
        return false;
    }
    x_result = result.getSolution(x);
    u_result = result.getSolution(u);
    return true;
}

void MPController::updateStates(const Eigen::VectorXd &new_start, const Eigen::VectorXd &new_target) {
    guess_x = Eigen::MatrixXd::Zero(2 * dof, N);
    for (int i = 0; i < 2 * dof; ++i) {
        guess_x.row(i) = Eigen::VectorXd::LinSpaced(N, new_start[i], new_target[i]).transpose();
    }
    prog.setInitialGuess(x, guess_x);
    guess_u = Eigen::MatrixXd::Zero(dof, N);
    prog.setInitialGuess(u, guess_u);
    start_constraint.evaluator()->set_bounds(new_start, new_start);
    target_constraint.evaluator()->set_bounds(new_target, new_target);
}

PiecewisePolynomial<double> MPController::reconstructStateTrajectory() {
    auto x_trajectory = reconstructTrajectory(result, time_step, N, x);
    return x_trajectory;
}

PiecewisePolynomial<double> MPController::reconstructInputTrajectory() {
    auto u_trajectory = reconstructTrajectory(result, time_step, N, u);
    return u_trajectory;
}

} // namespace vernon
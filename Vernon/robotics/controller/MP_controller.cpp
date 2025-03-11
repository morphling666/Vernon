//
// Created by teh on 3/8/2025.
//
#include "MP_controller.h"

MP_Controller::MP_Controller(
    int dof, int N, double time_step,
    Vernon::PhysicsEngine::MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>> *body)
    : dof(dof), N(N), time_step(time_step), body(body) {

    x = prog.NewContinuousVariables(2 * dof, N, "x");
    u = prog.NewContinuousVariables(dof, N, "u");

    solver_options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "LD_SLSQP");
}

void MP_Controller::initConstraints(const Eigen::VectorXd &start_state, const Eigen::VectorXd &target_state) {
    // initial guess for x and u for the start and target
    guess_x = Eigen::MatrixXd::Zero(2 * dof, N);
    for (int i = 0; i < 2 * dof; ++i) {
        guess_x.row(i) = Eigen::VectorXd::LinSpaced(N, start_state[i], target_state[i]).transpose();
    }
    prog.SetInitialGuess(x, guess_x);
    guess_u = Eigen::MatrixXd::Zero(dof, N);
    prog.SetInitialGuess(u, guess_u);

    // range constraint for u
    Eigen::VectorXd lower_bound = Eigen::VectorXd::Constant(dof, -1e12);
    Eigen::VectorXd upper_bound = Eigen::VectorXd::Constant(dof, 1e12);

    // fk constraint and cost function
    for (int i = 0; i < N - 1; i++) {

        shared_ptr<DirectCollocationConstraint> direct_collocation_constraint =
            std::make_shared<DirectCollocationConstraint>(body, 2 * dof, dof);
        direct_collocation_constraint->set_time_step(time_step);
        AddDirectCollocationConstraint(direct_collocation_constraint, x.block(0, i + 1, 2 * dof, 1),
                                       x.block(0, i, 2 * dof, 1), u.block(0, i, dof, 1), &prog);

        prog.AddBoundingBoxConstraint(lower_bound, upper_bound, u.block(0, i, dof, 1));
        prog.AddQuadraticCost(Eigen::Matrix2d::Identity(), Eigen::Vector2d::Zero(), u.block(0, i, dof, 1), true);
        prog.AddQuadraticCost(10 * Eigen::Matrix2d::Identity(), Eigen::Vector2d::Zero(), x.block(0, i, dof, 1), true);
    }

    // start and target state constraint
    start_constraint = prog.AddBoundingBoxConstraint(start_state, start_state, x.block(0, 0, 2 * dof, 1));
    target_constraint = prog.AddBoundingBoxConstraint(target_state, target_state, x.block(0, N - 1, 2 * dof, 1));
}

bool MP_Controller::solve() {
    result = solver.Solve(prog, std::nullopt, solver_options);
    if (!result.is_success()) {
        std::cerr << "Solver failed!" << std::endl;
        return false;
    }
    x_result = result.GetSolution(x);
    u_result = result.GetSolution(u);
    return true;
}

void MP_Controller::updateStates(const Eigen::VectorXd &new_start, const Eigen::VectorXd &new_target) {
    guess_x = Eigen::MatrixXd::Zero(2 * dof, N);
    for (int i = 0; i < 2 * dof; ++i) {
        guess_x.row(i) = Eigen::VectorXd::LinSpaced(N, new_start[i], new_target[i]).transpose();
    }
    prog.SetInitialGuess(x, guess_x);
    guess_u = Eigen::MatrixXd::Zero(dof, N);
    prog.SetInitialGuess(u, guess_u);
    start_constraint.evaluator()->set_bounds(new_start, new_start);
    target_constraint.evaluator()->set_bounds(new_target, new_target);
}

PiecewisePolynomial<double> MP_Controller::ReconstructStateTrajectory() {
    auto x_trajectory = ReconstructTrajectory(result, time_step, N, x);
    return x_trajectory;
}

PiecewisePolynomial<double> MP_Controller::ReconstructInputTrajectory() {
    auto u_trajectory = ReconstructTrajectory(result, time_step, N, u);
    return u_trajectory;
}
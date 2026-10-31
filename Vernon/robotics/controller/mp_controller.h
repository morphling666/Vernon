//
// Created by teh on 3/8/2025.
//

#ifndef VERNON_MP_CONTROLLER_H
#define VERNON_MP_CONTROLLER_H

#pragma once

#include "math/optimization/mathematical_program.h"
#include "math/solvers/nlopt_solver.h"
#include "robotics/planning/robot_constraints.h"
#include <Eigen/Dense>
#include <memory>

namespace vernon {

class MPController {
public:
    MPController() = default;
    MPController(int dof, int N, double time_step, physics::MultiBodyAutoDiff *body);
    void initConstraints(const Eigen::VectorXd &start_state, const Eigen::VectorXd &target_state);
    bool solve();
    void updateStates(const Eigen::VectorXd &new_start, const Eigen::VectorXd &new_target);
    PiecewisePolynomial<double> reconstructStateTrajectory();
    PiecewisePolynomial<double> reconstructInputTrajectory();
    MathematicalProgramResult getResult() const { return result; }
    Eigen::MatrixXd getSolutionX() const { return x_result; }
    Eigen::MatrixXd getSolutionU() const { return u_result; }

private:
    int dof, N;
    double time_step;
    physics::MultiBodyAutoDiff *body_;
    MathematicalProgram prog;
    MathematicalProgramResult result;
    Eigen::MatrixXd x_result, u_result;
    Eigen::MatrixXd guess_x;
    Eigen::MatrixXd guess_u;
    MatrixDecisionVariable<Eigen::Dynamic, Eigen::Dynamic> x, u;
    Binding<BoundingBoxConstraint> start_constraint, target_constraint;
    NloptSolver solver;
    SolverOptions solver_options;
};

} // namespace vernon

#endif // VERNON_MP_CONTROLLER_H
//
// Created by teh on 3/8/2025.
//

#ifndef VERNON_MP_CONTROLLER_H
#define VERNON_MP_CONTROLLER_H

#endif // VERNON_MP_CONTROLLER_H

#pragma once

#include "math/solvers/constraint_general.h"
#include "math/solvers/nlopt_solver.h"
#include "robotics/planning/mathematical_program.h"
#include <Eigen/Dense>
#include <memory>

using namespace std;

class MP_Controller {
public:
    MP_Controller() {}
    MP_Controller(int dof, int N, double time_step,
                  Vernon::PhysicsEngine::MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>> *body);
    void initConstraints(const Eigen::VectorXd &start_state, const Eigen::VectorXd &target_state);
    bool solve();
    void updateStates(const Eigen::VectorXd &new_start, const Eigen::VectorXd &new_target);
    PiecewisePolynomial<double> ReconstructStateTrajectory();
    PiecewisePolynomial<double> ReconstructInputTrajectory();
    MathematicalProgramResult getResult() const { return result; }
    Eigen::MatrixXd getSolutionX() const { return x_result; }
    Eigen::MatrixXd getSolutionU() const { return u_result; }

private:
    int dof, N;
    double time_step;
    Vernon::PhysicsEngine::MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>> *body;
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
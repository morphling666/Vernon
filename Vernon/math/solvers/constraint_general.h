//
// Created by teh on 12/31/2024.
//

#ifndef VERNON_GENERAL_CONSTAINT_H
#define VERNON_GENERAL_CONSTAINT_H

#pragma once

#include <limits>
#include <list>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/SparseCore>

#include "constraint.h"
#include "evaluator_base.h"
#include "math/eigen_type.h"
#include "math/solvers/binding.h"
#include "math/sparse_and_dense_matrix.h"
#include "math/symbolic/expression.h"
#include "physics_engine/multibody.h"
#include "robotics/planning/mathematical_program.h"
#include "robotics/planning/mathematical_program_result.h"
#include "robotics/planning/trajectories/piecewise_polynomial.h"
#include "robotics/robot.h"

using Expression = Vernon::Symbolic::Expression;
using Symbol = Vernon::Symbolic::Symbol;

/// Implements the direct collocation constraints for a first-order hold on
/// the input and a cubic polynomial representation of the state trajectories.
///
/// Note that the DirectCollocation implementation allocates only ONE of
/// these constraints, but binds that constraint multiple times (with
/// different decision variables, along the trajectory).
class DirectCollocationConstraint : public Constraint {

public:
    /// @see DirectCollocation constructor for a description of the parameters.
    /// @throws std::exception if `system` is not supported by this direct
    /// collocation method.
    DirectCollocationConstraint(Vernon::Robotics::Robot *robot, int num_states, int num_inputs);

    ~DirectCollocationConstraint() override = default;

    int num_states() const { return num_states_; }
    int num_inputs() const { return num_inputs_; }

protected:
    void DoEval(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const override;

    void DoEval(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const override;

    // void DoEval(const Eigen::Ref<const VectorX<symbolic::Variable>>& x,
    //            VectorX<symbolic::Expression>* y) const override;

private:
    void CalcDynamics_fk(const AutoDiffXd &h, const AutoDiffVecXd &state, const AutoDiffVecXd &input,
                         AutoDiffVecXd *xdot) const;

    Vernon::PhysicsEngine::MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>> *body_;

    const int num_states_{0};
    const int num_inputs_{0};
};

/// Returns a vector containing the elapsed time at each breakpoint.
Eigen::VectorXd GetSampleTimes(const double &time_step, const int &N);

PiecewisePolynomial<double> ReconstructInputTrajectory(const MathematicalProgramResult &result, const double &time_step,
                                                       const int &N,
                                                       const Eigen::Ref<const MatrixXDecisionVariable> &input);

// PiecewisePolynomial<double> ReconstructStateTrajectory(
//    const MathematicalProgramResult& result, const double& time_step, const int& N, const Eigen::Ref<const
//    MatrixXDecisionVariable>& state);

// Note: The order of arguments is a compromise between GSG and the desire to
// match the AddConstraint interfaces in MathematicalProgram.
/// Helper method to add a DirectCollocationConstraint to the @p prog,
/// ensuring that the order of variables in the binding matches the order
/// expected by the constraint.

Binding<Constraint> AddDirectCollocationConstraint(std::shared_ptr<DirectCollocationConstraint> constraint,
                                                   const Eigen::Ref<const VectorXDecisionVariable> &time_step,
                                                   const Eigen::Ref<const VectorXDecisionVariable> &next_state,
                                                   const Eigen::Ref<const VectorXDecisionVariable> &state,
                                                   const Eigen::Ref<const VectorXDecisionVariable> &input,
                                                   MathematicalProgram *prog);

#endif // VERNON_GENERAL_CONSTAINT_H

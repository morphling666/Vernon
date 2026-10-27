#include "convex_mpc.h"

#include "math/solvers/osqp_solver.h"
#include "physics_engine/physics_material.h"
#include "robotics/controller/linear_quadratic_regulator.h"
#include "utils/format.hpp"
#include "utils/utils.h"

#include <cmath>
#include <limits>

namespace vernon {
namespace robotics {

namespace {

// The state is roll, pitch, yaw, position, world angular velocity, world velocity, and gravity's acceleration, which
// makes gravity a term of the linear dynamics.
constexpr int state_size = 13;
constexpr int gravity_index = 12;
// A force's friction pyramid: four faces and the normal force's bounds.
constexpr int pyramid_rows = 5;

Eigen::Matrix<f64, state_size, 1> stateVector(const BodyState &state) {
    Eigen::Matrix<f64, state_size, 1> x;
    x << state.rpy, state.position, state.angular_velocity, state.velocity, -physics::gravity_acc;
    return x;
}

} // namespace

ConvexMpc::ConvexMpc(ConvexMpcOptions options) : options_(std::move(options)) {}

Result<LegArray<Eigen::Vector3d>, std::string> ConvexMpc::solve(const ConvexMpcProblem &problem) const {
    const int horizon = options_.horizon;
    if (static_cast<int>(problem.reference.size()) != horizon || static_cast<int>(problem.contacts.size()) != horizon) {
        return Err(utils::format("the MPC plans {} segments, yet has {} references and {} contact rows", horizon,
                                 problem.reference.size(), problem.contacts.size()));
    }
    LegArray<Eigen::Vector3d> forces;
    for (Eigen::Vector3d &force : forces) {
        force.setZero();
    }

    const f64 yaw = problem.state.rpy.z();
    const Eigen::Matrix3d yaw_rotation = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Matrix3d world_inertia_inverse =
        (yaw_rotation * options_.body_inertia * yaw_rotation.transpose()).inverse();
    Eigen::MatrixXd continuous_a = Eigen::MatrixXd::Zero(state_size, state_size);
    // Roll and pitch near zero: the Euler rates are the world angular velocity turned back by the yaw.
    continuous_a.block<3, 3>(0, 6) = yaw_rotation.transpose();
    continuous_a.block<3, 3>(3, 9).setIdentity();
    continuous_a(11, gravity_index) = 1.0;
    Eigen::MatrixXd continuous_b = Eigen::MatrixXd::Zero(state_size, 3 * leg_count);
    for (int leg = 0; leg < leg_count; ++leg) {
        continuous_b.block<3, 3>(6, 3 * leg) = world_inertia_inverse * utils::euclideanCross<f64>(problem.feet[leg]);
        continuous_b.block<3, 3>(9, 3 * leg) = Eigen::Matrix3d::Identity() / options_.mass;
    }
    const auto [discrete_a, discrete_b] = zeroOrderHold(continuous_a, continuous_b, options_.segment_time);

    // x[i + 1] = A^(i + 1) x[0] + sum_j A^(i - j) B u[j]: `propagated[d]` is A^d B.
    std::vector<Eigen::MatrixXd> propagated(horizon);
    propagated[0] = discrete_b;
    Eigen::MatrixXd free_motion(state_size * horizon, state_size);
    Eigen::MatrixXd power = discrete_a;
    for (int i = 0; i < horizon; ++i) {
        free_motion.middleRows(state_size * i, state_size) = power;
        power = discrete_a * power;
        if (i + 1 < horizon) {
            propagated[i + 1] = discrete_a * propagated[i];
        }
    }

    // The variables are the forces of the legs standing in each segment.
    std::vector<std::pair<int, int>> variables;
    for (int step = 0; step < horizon; ++step) {
        for (int leg = 0; leg < leg_count; ++leg) {
            if (problem.contacts[step][leg]) {
                variables.emplace_back(step, leg);
            }
        }
    }
    if (variables.empty()) {
        return Ok(forces);
    }
    const int size = 3 * static_cast<int>(variables.size());
    Eigen::MatrixXd response = Eigen::MatrixXd::Zero(state_size * horizon, size);
    for (usize v = 0; v < variables.size(); ++v) {
        const auto [step, leg] = variables[v];
        for (int i = step; i < horizon; ++i) {
            response.block(state_size * i, 3 * static_cast<int>(v), state_size, 3) =
                propagated[i - step].middleCols(3 * leg, 3);
        }
    }

    Eigen::VectorXd weights(state_size * horizon);
    Eigen::VectorXd reference(state_size * horizon);
    for (int i = 0; i < horizon; ++i) {
        for (int k = 0; k < 12; ++k) {
            weights(state_size * i + k) = options_.weights[k];
        }
        weights(state_size * i + gravity_index) = 0.0;
        reference.segment<state_size>(state_size * i) = stateVector(problem.reference[i]);
    }
    const Eigen::MatrixXd weighted = weights.asDiagonal() * response;
    Eigen::MatrixXd hessian = 2.0 * (response.transpose() * weighted);
    hessian.diagonal().array() += 2.0 * options_.force_weight;
    const Eigen::VectorXd gradient =
        2.0 * weighted.transpose() * (free_motion * stateVector(problem.state) - reference);

    const f64 mu = options_.friction;
    const f64 infinity = std::numeric_limits<f64>::infinity();
    const int rows = pyramid_rows * static_cast<int>(variables.size());
    Eigen::MatrixXd constraint = Eigen::MatrixXd::Zero(rows, size);
    Eigen::VectorXd lower(rows);
    Eigen::VectorXd upper(rows);
    Eigen::Matrix<f64, pyramid_rows, 3> pyramid;
    pyramid << 1, 0, -mu, -1, 0, -mu, 0, 1, -mu, 0, -1, -mu, 0, 0, 1;
    Eigen::Matrix<f64, pyramid_rows, 1> pyramid_lower;
    pyramid_lower << -infinity, -infinity, -infinity, -infinity, 0.0;
    Eigen::Matrix<f64, pyramid_rows, 1> pyramid_upper;
    pyramid_upper << 0.0, 0.0, 0.0, 0.0, options_.max_force;
    for (usize v = 0; v < variables.size(); ++v) {
        const int row = pyramid_rows * static_cast<int>(v);
        constraint.block<pyramid_rows, 3>(row, 3 * static_cast<int>(v)) = pyramid;
        lower.segment<pyramid_rows>(row) = pyramid_lower;
        upper.segment<pyramid_rows>(row) = pyramid_upper;
    }

    OSQPSolverInternal solver(
        std::move(hessian), gradient,
        OSQPSolverInternal::Constraint{std::move(constraint), std::move(upper), std::move(lower)});
    const OSQPSolverInternal::Result solution = solver.solve();
    if (solution.x.size() != size) {
        return Err(std::string("the MPC's QP found no solution"));
    }
    for (usize v = 0; v < variables.size() && variables[v].first == 0; ++v) {
        forces[variables[v].second] = solution.x.segment<3>(3 * static_cast<int>(v));
    }
    return Ok(forces);
}

} // namespace robotics
} // namespace vernon

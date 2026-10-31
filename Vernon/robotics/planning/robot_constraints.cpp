//
// Created by teh on 12/31/2024.
//
#include "robotics/planning/robot_constraints.h"
#include "math/autodiff_gradient.h"

namespace vernon {

DirectCollocationConstraint::DirectCollocationConstraint(physics::MultiBodyAutoDiff *body, int num_states,
                                                         int num_inputs)
    : Constraint(num_states, (2 * num_states) + num_inputs, Eigen::VectorXd::Zero(num_states),
                 Eigen::VectorXd::Zero(num_states)),
      num_states_(num_states), num_inputs_(num_inputs) {
    body_ = body;
}

void DirectCollocationConstraint::evalForwardKinematics(const double &h, const AutoDiffVecXd &x_with_dvars,
                                                        const AutoDiffVecXd &u_with_dvars,
                                                        AutoDiffVecXd *xdot_with_dvars) const {
    // input q[n], q_dot[n], u[n], get q_dot_dot[n+1]
    auto fk_result = body_->forwardKinematics(u_with_dvars, x_with_dvars.segment(num_states_ / 2, num_states_ / 2),
                                              x_with_dvars.segment(0, num_states_ / 2));

    // x[n+1] = x[n] + time_step * fk(x[n], u[n])
    // = x[n] + time_step * [q_dot[n], q_dot_dot[n]]
    // = x[n] + [fk_result.q_dot_dot * h^2 + q_dot[n] * h, fk_result.q_dot_dot * h]
    auto q_dot = x_with_dvars.segment(num_states_ / 2, num_states_ / 2) + fk_result.gv_dot * h;

    // Allocate a new vector to hold the concatenation
    AutoDiffVecXd concatenated(q_dot.size() + fk_result.gv_dot.size());

    // Copy the elements from q_dot
    concatenated.segment(0, q_dot.size()) = q_dot;

    // Copy the elements from fk_result.q_dot_dot
    concatenated.segment(q_dot.size(), fk_result.gv_dot.size()) = fk_result.gv_dot;

    xdot_with_dvars->resize(x_with_dvars.size());
    *xdot_with_dvars = x_with_dvars + concatenated * h;
    // std::cout << "result_in_con:" << std::endl;
    // std::cout << "fk_result_q_dot_dot_in_con: " << fk_result.q_dot_dot << std::endl;
    // std::cout << "x_with_dvars: " << x_with_dvars << std::endl;
    // std::cout << "u_with_dvars: " << u_with_dvars << std::endl;
    // std::cout << "xdot_with_dvars: " << *xdot_with_dvars << std::endl;
}

void DirectCollocationConstraint::evalImpl(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const {
    AutoDiffVecXd y_t;
    eval(x.cast<AutoDiffXd>(), &y_t);
    *y = extractValue(y_t);
}

// The format of the input to the eval() function is the
// tuple { time step, state 0, state 1, input 0},
// which has a total length of 1 + 2*num_states + num_inputs.
void DirectCollocationConstraint::evalImpl(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const {
    assert(x.size() == (2 * num_states_) + num_inputs_);

    // Extract our input variables:
    // h - current time (breakpoint)
    // x0, x1 state vector at time steps k, k+1
    // u0 input vector at time steps k
    // const AutoDiffXd h = x(0);
    const auto x1 = x.segment(0, num_states_);
    const auto x0 = x.segment(num_states_, num_states_);
    const auto u0 = x.segment((2 * num_states_), num_inputs_);

    AutoDiffVecXd xdot0_1;
    evalForwardKinematics(h, x0, u0, &xdot0_1);
    *y = x1 - xdot0_1;

    //// Cubic interpolation to get xcol and xdotcol.
    // const AutoDiffVecXd xcol = 0.5 * (x0 + x1) + h / 8 * (xdot0 - xdot1);
    // const AutoDiffVecXd xdotcol = -1.5 * (x0 - x1) / h - .25 * (xdot0 + xdot1);
    // AutoDiffVecXd g;
    // CalcDynamics(xcol, 0.5 * (u0 + u1), context_collocation_, &g);
    //*y = xdotcol - g;
}

Eigen::VectorXd getSampleTimes(const double &time_step, const int &N) {
    Eigen::VectorXd times(N);
    for (int i = 0; i < N; i++) {
        times[i] = i * time_step;
    }
    return times;
}

PiecewisePolynomial<double> reconstructTrajectory(const MathematicalProgramResult &result, const double &time_step,
                                                  const int &N,
                                                  const Eigen::Ref<const MatrixXDecisionVariable> &input) {

    Eigen::VectorXd times = getSampleTimes(time_step, N);
    std::vector<double> times_vec(N);
    std::vector<Eigen::MatrixXd> inputs(N);
    Eigen::MatrixXd u = result.getSolution(input);
    for (int i = 0; i < N; i++) {
        times_vec[i] = times(i);
        inputs[i] = u.col(i);
    }
    return PiecewisePolynomial<double>::firstOrderHold(times_vec, inputs);
}

// PiecewisePolynomial<double> ReconstructStateTrajectory(
//    const MathematicalProgramResult& result, const double& time_step, const int& N, const Eigen::Ref<const
//    MatrixXDecisionVariable>& state) { Eigen::VectorXd times = GetSampleTimes(time_step, N); std::vector<double>
//    times_vec(N); std::vector<Eigen::MatrixXd> states(N); std::vector<Eigen::MatrixXd> derivatives(N);
//
//    // Provide a fixed value for the input port and keep an alias around.
//    //const InputPort<double>* input_port =
//    //    system_->get_input_port_selection(input_port_index_);
//    //FixedInputPortValue* input_port_value{nullptr};
//    //if (input_port) {
//    //    input_port_value = &input_port->FixValue(
//    //        context_.get(), system_->AllocateInputVector(*input_port)->get_value());
//    //}
//
//    for (int i = 0; i < N; i++) {
//        times_vec[i] = times(i);
//        states[i] = result.GetSolution(state(i));
//        if (input_port) {
//            input_port_value->GetMutableVectorData<double>()->SetFromVector(
//                result.GetSolution(input(i)));
//        }
//        context_->SetContinuousState(states[i]);
//        derivatives[i] = system_->EvalTimeDerivatives(*context_).CopyToVector();
//    }
//    return PiecewisePolynomial<double>::CubicHermite(times_vec, states,
//                                                     derivatives);
//}

Binding<Constraint> addDirectCollocationConstraint(std::shared_ptr<DirectCollocationConstraint> constraint,
                                                   const Eigen::Ref<const VectorXDecisionVariable> &next_state,
                                                   const Eigen::Ref<const VectorXDecisionVariable> &state,
                                                   const Eigen::Ref<const VectorXDecisionVariable> &input,
                                                   MathematicalProgram *prog) {
    assert(state.size() == constraint->num_states());
    assert(next_state.size() == constraint->num_states());
    assert(input.size() == constraint->num_inputs());
    return prog->addConstraint(constraint, {next_state, state, input});
}

} // namespace vernon

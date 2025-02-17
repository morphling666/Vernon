//
// Created by teh on 12/31/2024.
//
#include "constraint_general.h"
#include "math/autodiff_gradient.h"

DirectCollocationConstraint::DirectCollocationConstraint(Vernon::Robotics::Robot *robot, int num_states, int num_inputs)
    : Constraint(num_states, 1 + (2 * num_states) + num_inputs, Eigen::VectorXd::Zero(num_states),
                 Eigen::VectorXd::Zero(num_states)),
      num_states_(num_states), num_inputs_(num_inputs) {
    body_ = robot->build_skeleton();
}

void DirectCollocationConstraint::CalcDynamics_fk(const AutoDiffXd &h, const AutoDiffVecXd &x_with_dvars,
                                                  const AutoDiffVecXd &u_with_dvars,
                                                  AutoDiffVecXd *xdot_with_dvars) const {
    auto fk_result = body_->forwardKinematics(u_with_dvars, x_with_dvars.segment(num_states_ / 2, num_states_ / 2),
                                              x_with_dvars.segment(0, num_states_ / 2));
    auto q_dot = x_with_dvars.segment(num_states_ / 2, num_states_ / 2) + fk_result.q_dot_dot * h;
    // xdot0_1 = x[n] + time_step * fk(x[n], u[n]) = x[n] + time_step * [q_dot, q_dot_dot]
    // = x[n] + time_step * [fk_result.q_dot_dot * time_step + x[n].segment, fk_result.q_dot_dot]

    // Allocate a new vector to hold the concatenation
    AutoDiffVecXd concatenated(q_dot.size() + fk_result.q_dot_dot.size());

    // Copy the elements from q_dot
    concatenated.segment(0, q_dot.size()) = q_dot;

    // Copy the elements from fk_result.q_dot_dot
    concatenated.segment(q_dot.size(), fk_result.q_dot_dot.size()) = fk_result.q_dot_dot;

    xdot_with_dvars->resize(x_with_dvars.size());
    *xdot_with_dvars = x_with_dvars + concatenated * h;
}

void DirectCollocationConstraint::DoEval(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::VectorXd *y) const {
    AutoDiffVecXd y_t;
    Eval(x.cast<AutoDiffXd>(), &y_t);
    *y = ExtractValue(y_t);
}

// The format of the input to the eval() function is the
// tuple { time step, state 0, state 1, input 0},
// which has a total length of 1 + 2*num_states + num_inputs.
void DirectCollocationConstraint::DoEval(const Eigen::Ref<const AutoDiffVecXd> &x, AutoDiffVecXd *y) const {
    assert(x.size() == 1 + (2 * num_states_) + num_inputs_);

    // Extract our input variables:
    // h - current time (breakpoint)
    // x0, x1 state vector at time steps k, k+1
    // u0 input vector at time steps k
    const AutoDiffXd h = x(0);
    const auto x1 = x.segment(1, num_states_);
    const auto x0 = x.segment(1 + num_states_, num_states_);
    const auto u0 = x.segment(1 + (2 * num_states_), num_inputs_);

    AutoDiffVecXd xdot0_1;
    CalcDynamics_fk(h, x0, u0, &xdot0_1);
    *y = xdot0_1 - x1;

    //// Cubic interpolation to get xcol and xdotcol.
    // const AutoDiffVecXd xcol = 0.5 * (x0 + x1) + h / 8 * (xdot0 - xdot1);
    // const AutoDiffVecXd xdotcol = -1.5 * (x0 - x1) / h - .25 * (xdot0 + xdot1);
    // AutoDiffVecXd g;
    // CalcDynamics(xcol, 0.5 * (u0 + u1), context_collocation_, &g);
    //*y = xdotcol - g;
}

Eigen::VectorXd GetSampleTimes(const double &time_step, const int &N) {
    Eigen::VectorXd times(N);
    for (int i = 0; i < N; i++) {
        times[i] = i * time_step;
    }
    return times;
}

PiecewisePolynomial<double> ReconstructInputTrajectory(const MathematicalProgramResult &result, const double &time_step,
                                                       const int &N,
                                                       const Eigen::Ref<const MatrixXDecisionVariable> &input) {

    Eigen::VectorXd times = GetSampleTimes(time_step, N);
    std::vector<double> times_vec(N);
    std::vector<Eigen::MatrixXd> inputs(N);
    Eigen::MatrixXd u = result.GetSolution(input);
    for (int i = 0; i < N; i++) {
        times_vec[i] = times(i);
        inputs[i] = u.col(i);
    }
    return PiecewisePolynomial<double>::FirstOrderHold(times_vec, inputs);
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

Binding<Constraint> AddDirectCollocationConstraint(std::shared_ptr<DirectCollocationConstraint> constraint,
                                                   const Eigen::Ref<const VectorXDecisionVariable> &time_step,
                                                   const Eigen::Ref<const VectorXDecisionVariable> &next_state,
                                                   const Eigen::Ref<const VectorXDecisionVariable> &state,
                                                   const Eigen::Ref<const VectorXDecisionVariable> &input,
                                                   MathematicalProgram *prog) {
    assert(time_step.size() == 1);
    std::cout << "size:" << state.size() << std::endl;
    std::cout << "num_states:" << constraint->num_states() << std::endl;
    assert(state.size() == constraint->num_states());
    assert(next_state.size() == constraint->num_states());
    assert(input.size() == constraint->num_inputs());
    return prog->AddConstraint(constraint, {time_step, state, next_state, input});
}

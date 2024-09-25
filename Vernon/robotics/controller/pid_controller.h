#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <eigen3/Eigen/Eigen>

namespace Vernon {
namespace Controller {

class PidController {
public:
    PidController(const Eigen::VectorXd &state, Eigen::MatrixXd *M, Eigen::VectorXd *C, double Kp, double Kd,
                  double Ki = 0)
        : _Kp(Kp), _Ki(Ki), _Kd(Kd), desire_state(state), alpha(M), beta(C) {
        acc_err = Eigen::VectorXd::Zero(state.size() / 2);
    }
    void setDesireState(const Eigen::VectorXd &state) {
        desire_state = state;
        acc_err.setZero();
    }
    /// \brief return u = Kp(x - x_d) + Ki (acc_error * delta_t) + Kd (cur_error - prev_error) / delta_t
    Eigen::VectorXd updateInput(const Eigen::VectorXd &state, double delta_t) {
        int DoF = state.size() / 2;
        Eigen::VectorXd q_err = desire_state.segment(0, DoF) - state.segment(0, DoF);
        Eigen::VectorXd q_dot_err = desire_state.segment(DoF, DoF) - state.segment(DoF, DoF);
        acc_err += q_err;
        return (*alpha) * (_Kp * q_err + _Kd * q_dot_err + _Ki * acc_err * delta_t) + (*beta);
    }

private:
    double _Kp;
    double _Ki;
    double _Kd;
    Eigen::VectorXd desire_state;
    Eigen::VectorXd acc_err;
    // \tau = alpha * (Kp(q_d - q) + Kd(q_dot_d - q_dot) + Ki (q_d - q) delta_t) + beta
    Eigen::MatrixXd *alpha;
    Eigen::VectorXd *beta;
};

} // namespace Controller
} // namespace Vernon

#endif
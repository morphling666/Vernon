#include "controller.h"

void LegController::setCommand(int fid, ControlCommand cmd) { foot_commands_[fid] = std::move(cmd); }

OutputData LegController::update(const std::array<InputData, 4> &datas) {
    OutputData outputs;
    for (int leg = 0; leg < 4; leg++) {
        // tauFF
        Eigen::Vector3d legTorque = foot_commands_[leg].tauFeedForward;
        // forceFF
        Eigen::Vector3d footForce = foot_commands_[leg].forceFeedForward;

        // cartesian PD
        footForce += foot_commands_[leg].kpCartesian * (foot_commands_[leg].pDes - datas[leg].pos);
        footForce += foot_commands_[leg].kdCartesian * (foot_commands_[leg].vDes - datas[leg].vel);

        // Torque
        legTorque += datas[leg].J.transpose() * footForce;

        // set command:
        outputs.tau_abad_ff[leg] = legTorque(0);
        outputs.tau_hip_ff[leg] = legTorque(1);
        outputs.tau_knee_ff[leg] = legTorque(2);

        // joint space pd
        // joint space PD
        // outputs->kd_abad[leg] = foot_commands_[leg].kdJoint(0, 0);
        // outputs->kd_hip[leg] = foot_commands_[leg].kdJoint(1, 1);
        // outputs->kd_knee[leg] = foot_commands_[leg].kdJoint(2, 2);

        // outputs->kp_abad[leg] = foot_commands_[leg].kpJoint(0, 0);
        // outputs->kp_hip[leg] = foot_commands_[leg].kpJoint(1, 1);
        // outputs->kp_knee[leg] = foot_commands_[leg].kpJoint(2, 2);

        // outputs->q_des_abad[leg] = foot_commands_[leg].qDes(0);
        // outputs->q_des_hip[leg] = foot_commands_[leg].qDes(1);
        // outputs->q_des_knee[leg] = foot_commands_[leg].qDes(2);

        // outputs->qd_des_abad[leg] = foot_commands_[leg].qdDes(0);
        // outputs->qd_des_hip[leg] = foot_commands_[leg].qdDes(1);
        // outputs->qd_des_knee[leg] = foot_commands_[leg].qdDes(2);

        // estimate torque
        // datas[leg].tauEstimate =
        //     legTorque +
        //     commands[leg].kpJoint * (commands[leg].qDes - datas[leg].q) +
        //     commands[leg].kdJoint * (commands[leg].qdDes - datas[leg].qd);

        // outputs.flags[leg] = _legsEnabled ? 1 : 0;
    }
    return outputs;
}

#include "little_dog.h"
#include "math/solvers/osqp_solver.h"
#include "robotics/controller/linear_quadratic_regulator.h"
#include "robotics/urdf_loader.h"
using namespace vernon;

Locomotion::Locomotion(double dt, int iterations_per_mpc)
    : dt_(dt), mpc_time_(iterations_per_mpc * dt), iterations_per_mpc_(iterations_per_mpc),
      horizon_length_(10), gaits_{OffsetDurationGait{horizon_length_, Eigen::Vector4i::Zero(),
                                                     Eigen::Vector4i(10, 10, 10, 10), "Standing"},
                                  OffsetDurationGait{horizon_length_, Eigen::Vector4i(0, 3, 5, 8),
                                                     Eigen::Vector4i(5, 5, 5, 5), "Walking"}} {

    trajectory_.resize(12, 36);
    // setup_problem(mpc_time_, horizon_length_, 0.4, 120);

    for (int i = 0; i < foot_num; ++i) {
        first_swing_.set(i);
    }

    // initSparseMPC();

    body_desire_pos_.setZero();
    body_desire_vel_.setZero();
    body_desire_acc_.setZero();
}

void Locomotion::setupMpc(int horizon, double dt) {
    // calculate Q and R size
}

void Locomotion::solveConvexMpc(const EstimatedState &state) {
    // iterationsBetweenMPC = 30;
    if ((iteration_counter_ % iterations_per_mpc_) == 0) {

        const Eigen::VectorXd &pos = state.position;

        Eigen::Vector3d v_des_robot(vel_xy_des_.x(), vel_xy_des_.y(), 0);
        Eigen::Vector3d v_des_world = omni_mode_ ? v_des_robot : state.rBody.transpose() * v_des_robot;

        Eigen::VectorXd traj_initial(12);
        if (current_gait_ == GaitKind::Standing) {

            traj_initial << rpy_des_.x(), // roll
                rpy_des_.y(),             // pitch
                stand_traj_[5],           // yaw
                stand_traj_[0],           // p_x
                stand_traj_[1],           // p_y
                body_height_,             // p_z
                0,                        // w_x
                0,                        // w_y
                0,                        // w_z
                0,                        // v_x
                0,                        // v_y
                0;                        // v_z

            for (int i = 0; i < horizon_length_; i++) {
                trajectory_.col(i) = traj_initial;
            }
        } else {
            const double max_pos_error = .1;
            double x_start = world_position_desired_[0];
            double y_start = world_position_desired_[1];

            if (x_start - pos[0] > max_pos_error)
                x_start = pos[0] + max_pos_error;
            if (pos[0] - x_start > max_pos_error)
                x_start = pos[0] - max_pos_error;

            if (y_start - pos[1] > max_pos_error)
                y_start = pos[1] + max_pos_error;
            if (pos[1] - y_start > max_pos_error)
                y_start = pos[1] - max_pos_error;

            world_position_desired_[0] = x_start;
            world_position_desired_[1] = y_start;

            traj_initial << rpy_comp_[0], // roll
                rpy_comp_[1],             // pitch
                rpy_des_(2),              // yaw
                x_start,                  // p_x
                y_start,                  // p_y
                body_height_,             // p_z
                0,                        // w_x
                0,                        // w_y
                yaw_turn_rate_,           // w_z
                v_des_world[0],           // v_x
                v_des_world[1],           // v_y
                0;                        // v_z

            for (int i = 0; i < horizon_length_; i++) {
                trajectory_.col(i) = traj_initial;

                if (i == 0) // start at current position  TODO consider not doing this
                {
                    // trajectory_(3, 0) = hw_i->state_estimator->se_pBody[0];
                    // trajectory_(4, 0) = hw_i->state_estimator->se_pBody[1];
                    trajectory_(2, 0) = state.rpy[2];
                } else {
                    // x = x + dt*v_x
                    trajectory_(3, i) = trajectory_(3, i) + mpc_time_ * v_des_world[0];
                    // y = y + dt*v_y
                    trajectory_(4, i) = trajectory_(4, i) + mpc_time_ * v_des_world[1];
                    // yaw = yaw+dt*w_z
                    trajectory_(2, i) = trajectory_(2, i) + mpc_time_ * yaw_turn_rate_;
                }
            }
        }
        // Timer solveTimer;

        // if (_parameters->cmpc_use_sparse > 0.5) {
        //     solveSparseMPC(mpcTable, data);
        // } else {
        //     solveDenseMPC(mpcTable, data);
        // }

        // get A and B
        double phi = 0;
        Eigen::Matrix3d inverse_I;
        double mass = 0;
        std::vector<Eigen::Vector3d> r_pos;
        Eigen::MatrixXd Ac = Eigen::MatrixXd::Zero(13, 13);
        Eigen::Matrix3d Rz;
        Rz << std::cos(phi), std::sin(phi), 0, -std::sin(phi), std::cos(phi), 0, 0, 0, 1;
        Ac.block(0, 6, 3, 3) = Rz;
        Ac.block(3, 9, 3, 3).setIdentity();
        Ac(11, 12) = 1.0;
        Eigen::MatrixXd Bc = Eigen::MatrixXd::Zero(13, 12);
        // I w_dot = sum_i{r_i x f_i}
        Bc.block(6, 0, 3, 3) = inverse_I * utils::euclideanCross(r_pos[0]);
        Bc.block(6, 3, 3, 3) = inverse_I * utils::euclideanCross(r_pos[1]);
        Bc.block(6, 6, 3, 3) = inverse_I * utils::euclideanCross(r_pos[2]);
        Bc.block(6, 9, 3, 3) = inverse_I * utils::euclideanCross(r_pos[3]);
        // sum_i{f_i} + mg = m * a
        Bc.block(9, 0, 3, 3) = Eigen::Matrix3d::Identity() / mass;
        Bc.block(9, 3, 3, 3) = Eigen::Matrix3d::Identity() / mass;
        Bc.block(9, 6, 3, 3) = Eigen::Matrix3d::Identity() / mass;
        Bc.block(9, 9, 3, 3) = Eigen::Matrix3d::Identity() / mass;
        // discretize
        auto [Ad, Bd] = robotics::zeroOrderHold(Ac, Bc, mpc_time_);
        int N = horizon_length_;
        int nx = 13;
        int nu = 12;
        int nz = nx + nu;
        double alpha = 0.1;
        double mu = 0.4;
        double f_max = 100;
        double f_min = -100;
        const Eigen::MatrixXd &xref = trajectory_;
        // constraints:
        //  [theta]        [theta]        [f1]
        //  [ pos ]        [ pos ]        [f2]
        // d[  w  ] = Ac * [  w  ] + Bc * [f3]
        //  [  v  ]        [  v  ]        [f4]
        //  [  g  ]        [  g  ]
        // x(12) = g
        // min < f(2) < max
        // -u *f(2)<= f(0) <= u*f(2)
        // -u *f(2)<= f(1) <= u*f(2)

        // x[i+1] = Ad*x[i] + Bd*u[i]
        std::vector<Eigen::MatrixXd> Ad_list;
        std::vector<Eigen::MatrixXd> Bd_list;
        Eigen::MatrixXd A_qp = Eigen::MatrixXd::Zero(nx * N, nx);
        Eigen::MatrixXd B_qp = Eigen::MatrixXd::Zero(nx * N, nu * N);
        // I, Ad, Ad*Ad,... , Ad^{n-1}
        std::vector<Eigen::MatrixXd> Ad_exp(N + 1);
        // Bd*u[0] - x[1] = -Ad*x[0]
        // x[1] = Ad*x[0] + Bd*u[0]
        // x[2] = Ad*x[1] + Bd*u[1] = Ad^2*x[0] + Ad*Bd*u[0] + Bd*u[1]
        // x[3] = Ad*x[2] + Bd*u[2] = Ad^3*x[0] + Ad^2*Bd*u[0] + Ad*Bd*u[1] + Bd*u[2]
        // X = [ Ad ]*x[0] + [ Bd      0    0 ] * U = A_qp * x[0] + B_qp * U
        //     [Ad^2]        [Ad*Bd    Bd   0 ]
        //     [Ad^3]        [Ad^2*Bd Ad*Bd Bd]
        // J = min_i{||A_qp * x[0] + B_qp * U - X_ref||_L + ||U||_K}
        Ad_exp[0] = Eigen::MatrixXd::Identity(nx, nx);
        for (int i = 0; i < N; ++i) {
            Ad_exp[i + 1] = Ad_list[i] * Ad_exp[i];
            A_qp.block(i * nx, 0, nx, nx) = Ad_exp[i + 1];
            for (int j = 0; j < (i + 1); ++j) {
                B_qp.block(i * nx, j * nu, nx, nu) = Ad_exp[i - j] * Bd_list[j];
            }
        }
        Eigen::Vector<double, 12> Q;
        Q << 0.25, 0.25, 10, 2, 2, 50, 0, 0, 0.3, 0.2, 0.2, 0.1;
        Eigen::MatrixXd L_diag = Eigen::MatrixXd::Zero(nx * N, nx * N);
        Eigen::MatrixXd K_diag = alpha * Eigen::MatrixXd::Identity(nu * N, nu * N);
        for (int i = 0; i < N; ++i) {
            L_diag.block(i * nx, i * nx, nx - 1, nx - 1).diagonal() = Q;
        }
        // J = min{0.5*(x[0]^T*A_qp^T*L + U^T*B_qp^T*L - X_ref^T*L)*(A_qp*x[0]+B_qp*U-X_ref) + 0.5*U^T*K*U}
        //   = min{U^T*B_qp^T*L*A_qp*x[0] + 0.5*U^T*B_qp^T*L*B_qp*U - U^T*B_qp^T*L*X_ref + 0.5*U^T*K*U}
        // J = min_U{U^T*H*U + U^T*g}
        // sub u_min <= C*U < u_max
        // H = (B_qp^T*L*B_qp + K)
        // y = X_ref
        // g = B_qp^T*L*(A_qp*x[0]-y)
        Eigen::VectorXd y = utils::vectorization(xref.block(0, 1, nx, N));
        Eigen::MatrixXd H = 2 * (B_qp.transpose() * L_diag * B_qp + K_diag);
        Eigen::VectorXd g = 2 * B_qp.transpose() * L_diag * (A_qp * xref.col(0) - y);
        int reaction_force_constraint_num = nu * N * 2;
        Eigen::VectorXd ub = Eigen::VectorXd::Zero(reaction_force_constraint_num);
        Eigen::VectorXd lb = Eigen::VectorXd::Zero(reaction_force_constraint_num);
        Eigen::MatrixXd C = Eigen::MatrixXd::Zero(reaction_force_constraint_num, nu * N);
        // f_min <= f_z <= f_max
        // -u *f_z<= f_x <= u*f_z
        // -u *f_z<= f_y <= u*f_z
        // [-INF]    [1 0 -mu][f_x]    [  0  ]
        // [-INF] <= [0 1 -mu][f_y] <= [  0  ]
        // [-INF]    [0 0  1 ][f_z]    [f_max]
        // [  0  ]    [1 0 mu][f_x]    [INF]
        // [  0  ] <= [0 1 mu][f_y] <= [INF]
        // [f_min]    [0 0  1][f_z]    [INF]
        Eigen::Matrix3d cm1 = Eigen::Matrix3d::Identity();
        cm1(0, 2) = -mu;
        cm1(1, 2) = -mu;
        Eigen::Matrix3d cm2 = Eigen::Matrix3d::Identity();
        cm2(0, 2) = mu;
        cm2(1, 2) = mu;
        for (int i = 0; i < N; ++i) {
            C.block(i * 3, i * 3, 3, 3) = cm1;
            C.block(i * 3 * 2, i * 3, 3, 3) = cm2;
            lb.segment(i * 3, 3) = Eigen::Vector3d::Constant(-std::numeric_limits<double>::infinity());
            lb.segment(i * 3 * 2, 3) = Eigen::Vector3d(0, 0, f_min);
            ub.segment(i * 3, 3) = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
            ub.segment(i * 3 * 2, 3) = Eigen::Vector3d(0, 0, f_max);
        }
        // solve
        OSQPSolverInternal solver(std::move(H), std::move(g),
                                  OSQPSolverInternal::Constraint{std::move(C), std::move(ub), std::move(lb)});
        auto result = solver.solve();
    }
}

void Locomotion::setupParam(const EstimatedState &state) {
    body_height_ = quadruped_->bodyHeight().z();

    double x_vel_cmd;
    double y_vel_cmd;
    double filter = 0.1;
    // if (data.controlParameters->use_rc) {
    //     const rc_control_settings *rc_cmd = data._desiredStateCommand->rcCommand;
    //     data.userParameters->cmpc_gait = rc_cmd->variable[0];
    //     _yaw_turn_rate = -rc_cmd->omega_des[2];
    //     x_vel_cmd = rc_cmd->v_des[0];
    //     y_vel_cmd = rc_cmd->v_des[1] * 0.5;
    //     _body_height += rc_cmd->height_variation * 0.08;
    // } else {
    //     yaw_turn_rate_ = data._desiredStateCommand->rightAnalogStick[0];
    //     x_vel_cmd = data._desiredStateCommand->leftAnalogStick[1];
    //     y_vel_cmd = data._desiredStateCommand->leftAnalogStick[0];
    // }
    vel_xy_des_.x() = vel_xy_des_.x() * (1 - filter) + x_vel_cmd * filter;
    vel_xy_des_.y() = vel_xy_des_.y() * (1 - filter) + y_vel_cmd * filter;

    rpy_des_(2) = state.rpy(2) + dt_ * yaw_turn_rate_;
}

void Locomotion::step(const EstimatedState &seResult) {

    setupParam(seResult);
    // Check if transition to standing
    GaitKind cmd_gait = GaitKind::Standing;
    // transist to stand or first run
    if (((cmd_gait == GaitKind::Standing) && current_gait_ != GaitKind::Standing) || first_run_) {
        stand_traj_(0) = seResult.position[0];
        stand_traj_(1) = seResult.position[1];
        // body height
        stand_traj_(2) = 0.21;
        // roll,pitch,yaw
        stand_traj_(3) = 0;
        stand_traj_(4) = 0;
        stand_traj_(5) = seResult.rpy(2);
        world_position_desired_(0) = stand_traj_(0);
        world_position_desired_(1) = stand_traj_(1);
    }
    // current gait
    Gait &gait = gaits_.at(static_cast<int>(current_gait_));

    // integrate position setpoint
    Eigen::Vector3d v_des_robot(vel_xy_des_.x(), vel_xy_des_.y(), 0);
    Eigen::Vector3d v_des_world = omni_mode_ ? v_des_robot : seResult.rBody.transpose() * v_des_robot;
    Eigen::Vector3d v_robot = seResult.vWorld;

    // Integral-esque pitche and roll compensation
    if (std::abs(v_robot[0]) > .2) // avoid dividing by zero
    {
        rpy_int_[1] += dt_ * (rpy_des_.y() - seResult.rpy[1]) / v_robot[0];
    }
    if (std::abs(v_robot[1]) > 0.1) {
        rpy_int_[0] += dt_ * (rpy_des_.x() - seResult.rpy[0]) / v_robot[1];
    }

    rpy_int_[0] = std::min(std::max(rpy_int_[0], -.25), .25);
    rpy_int_[1] = std::min(std::max(rpy_int_[1], -.25), .25);
    rpy_comp_[1] = v_robot[0] * rpy_int_[1];
    rpy_comp_[0] = v_robot[1] * rpy_int_[0];
    /// TODO: add pronking
    // rpy_comp_[0] = v_robot[1] * rpy_int_[0] * (cmd_gait != 8); // turn off for pronking

    for (int i = 0; i < foot_num; i++) {
        pFoot[i] = seResult.position +
                   seResult.rBody.transpose() *
                       (quadruped_->getHipLocation(static_cast<FootId>(i)) + quadruped_->legController().position(i));
    }

    if (current_gait_ != GaitKind::Standing) {
        world_position_desired_ += dt_ * Eigen::Vector3d(v_des_world[0], v_des_world[1], 0);
    }

    current_gait_ = cmd_gait;

    // some first time initialization
    if (first_run_) {
        world_position_desired_[0] = seResult.position[0];
        world_position_desired_[1] = seResult.position[1];
        world_position_desired_[2] = seResult.rpy[2];

        for (int i = 0; i < foot_num; i++) {

            foot_swing_trajectories_[i].setHeight(0.05);
            foot_swing_trajectories_[i].setInitialPosition(pFoot[i]);
            foot_swing_trajectories_[i].setFinalPosition(pFoot[i]);
        }
        first_run_ = false;
    }
    // foot placement
    for (int l = 0; l < foot_num; l++) {
        swingTimes[l] = gait.getCurrentSwingTime(mpc_time_, l);
    }

    Eigen::Matrix3d Kp;
    Kp << 700, 0, 0, 0, 700, 0, 0, 0, 150;
    Eigen::Matrix3d Kp_stance = 0 * Kp;

    Eigen::Matrix3d Kd;
    Kd << 7, 0, 0, 0, 7, 0, 0, 0, 7;
    Eigen::Matrix3d Kd_stance = Kd;

    gait.setIterations(iterations_per_mpc_, iteration_counter_);
    Eigen::Vector4d contactStates = gait.getContactState();
    Eigen::Vector4d swingStates = gait.getSwingState();

    solveConvexMpc(seResult);

    ++iteration_counter_;
    Eigen::Vector4d se_contactState(0, 0, 0, 0);
    // M*v_dot + C = M(Kp*(q-q)+Kd*(v-v)) + C
    // v_w = J*v, J \in [3x3] v \in [3x1]
    for (int foot = 0; foot < foot_num; foot++) {
        double contactState = contactStates[foot];
        double swingState = swingStates[foot];
        if (swingState > 0) // foot is in swing
        {
            if (first_swing_[foot]) {
                first_swing_[foot] = false;
                foot_swing_trajectories_[foot].setInitialPosition(pFoot[foot]);
            }
            foot_swing_trajectories_[foot].computeSwingTrajectoryBezier(swingState, swingTimes[foot]);

            Eigen::Vector3d pDesFootWorld = foot_swing_trajectories_[foot].getPosition();
            Eigen::Vector3d vDesFootWorld = foot_swing_trajectories_[foot].getVelocity();
            Eigen::Vector3d pDesLeg = seResult.rBody * (pDesFootWorld - seResult.position) -
                                      quadruped_->getHipLocation(static_cast<FootId>(foot));
            Eigen::Vector3d vDesLeg = seResult.rBody * (vDesFootWorld - seResult.vWorld);

            // Update for WBC
            // pFoot_des[foot] = pDesFootWorld;
            // vFoot_des[foot] = vDesFootWorld;
            // aFoot_des[foot] = foot_swing_trajectories_[foot].getAcceleration();

            if (!use_wbc_) {
                // Update leg control command regardless of the usage of WBIC
                ControlCommand cmd;
                cmd.pDes = pDesLeg;
                cmd.vDes = vDesLeg;
                cmd.kpCartesian = Kp;
                cmd.kdCartesian = Kd;
                quadruped_->legController().setCommand(foot, std::move(cmd));
                // data._legController->commands[foot].pDes = pDesLeg;
                // data._legController->commands[foot].vDes = vDesLeg;
                // data._legController->commands[foot].kpCartesian = Kp;
                // data._legController->commands[foot].kdCartesian = Kd;
            }
        } else // foot is in stance
        {
            first_swing_[foot] = true;

            Eigen::Vector3d pDesFootWorld = foot_swing_trajectories_[foot].getPosition();
            Eigen::Vector3d vDesFootWorld = foot_swing_trajectories_[foot].getVelocity();
            Eigen::Vector3d pDesLeg = seResult.rBody * (pDesFootWorld - seResult.position) -
                                      quadruped_->getHipLocation(static_cast<FootId>(foot));
            Eigen::Vector3d vDesLeg = seResult.rBody * (vDesFootWorld - seResult.vWorld);
            // cout << "Foot " << foot << " relative velocity desired: " << vDesLeg.transpose() << "\n";

            if (!use_wbc_) {
                ControlCommand cmd;
                cmd.pDes = pDesLeg;
                cmd.vDes = vDesLeg;
                cmd.kpCartesian = Kp_stance;
                cmd.kdCartesian = Kd_stance;
                cmd.forceFeedForward = f_ff[foot];
                cmd.kdJoint = Eigen::Matrix3d::Identity() * 0.2;

                quadruped_->legController().setCommand(foot, std::move(cmd));
                // data._legController->commands[foot].pDes = pDesLeg;
                // data._legController->commands[foot].vDes = vDesLeg;
                // data._legController->commands[foot].kpCartesian = Kp_stance;
                // data._legController->commands[foot].kdCartesian = Kd_stance;

                // data._legController->commands[foot].forceFeedForward = f_ff[foot];
                // data._legController->commands[foot].kdJoint = Mat3<float>::Identity() * 0.2;

                //      footSwingTrajectories[foot]->updateFF(hw_i->leg_controller->leg_datas[foot].q,
                //                                          hw_i->leg_controller->leg_datas[foot].qd, 0); todo removed
                // hw_i->leg_controller->leg_commands[foot].tau_ff += 0*footSwingController[foot]->getTauFF();
            } else { // Stance foot damping
                ControlCommand cmd;
                cmd.pDes = pDesLeg;
                cmd.vDes = vDesLeg;
                cmd.kpCartesian = 0. * Kp_stance;
                cmd.kdCartesian = Kd_stance;
                quadruped_->legController().setCommand(foot, std::move(cmd));
                // data._legController->commands[foot].pDes = pDesLeg;
                // data._legController->commands[foot].vDes = vDesLeg;
                // data._legController->commands[foot].kpCartesian = 0. * Kp_stance;
                // data._legController->commands[foot].kdCartesian = Kd_stance;
            }
            //            cout << "Foot " << foot << " force: " << f_ff[foot].transpose() << "\n";
            se_contactState[foot] = contactState;

            // Update for WBC
            // Fr_des[foot] = -f_ff[foot];
        }
    }
}

LittleDog::LittleDog() : locomotion_(0.002, 27 / 2) {
    robotics::URDFLoader loader(vernon_base_dir + "robotics/models/littledog/LittleDog.urdf");
    loader >> *this;
}

Eigen::Vector3d LittleDog::getHipLocation(FootId foot_id) const {
    Eigen::Vector3d location;
    const physics::kinematics::Joint *joint = nullptr;
    switch (foot_id) {
    case FootId::FrontLeft:
        joint = getJoint("front_left_hip");
        break;
    case FootId::FrontRight:
        joint = getJoint("front_right_hip");
        break;
    case FootId::BackLeft:
        joint = getJoint("back_left_hip");
        break;
    case FootId::BackRight:
        joint = getJoint("back_left_hip");
        break;
    }
    VERNON_EXPECT(!joint, "foot id should be in range of 0 ~ 3.");
    return joint->frame().worldOrigin().cast<double>();
}

Eigen::Vector3d LittleDog::bodyHeight() const { return getLink("body")->frame().worldOrigin().cast<double>(); }

EstimatedState LittleDog::estimateCurrentState() {
    Eigen::VectorXd x = getStateVector();
    int dof = degreeOfFreedom();
    int config_len = configLength();
    return EstimatedState{x.segment(0, config_len), x.segment(config_len, dof)};
}
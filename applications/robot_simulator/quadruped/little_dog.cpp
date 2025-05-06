#include "little_dog.h"
#include "math/solvers/osqp_solver.h"
#include "robotics/controller/linear_quadratic_regulator.h"
#include "robotics/urdf_loader.h"
using namespace vernon;
using namespace vernon::physics;

Locomotion::Locomotion(LittleDog *quadruped, double dt, int iterations_per_mpc)
    : dt_(dt), mpc_time_(iterations_per_mpc * dt), iterations_per_mpc_(iterations_per_mpc),
      horizon_length_(10), gaits_{OffsetDurationGait{horizon_length_, Eigen::Vector4i::Zero(),
                                                     Eigen::Vector4i(10, 10, 10, 10), "Standing"},
                                  OffsetDurationGait{horizon_length_, Eigen::Vector4i(0, 3, 5, 8),
                                                     Eigen::Vector4i(5, 5, 5, 5), "Walking"}},
      quadruped_(quadruped) {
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

void Locomotion::solveConvexMpc(const EstimatedState &state, const Eigen::Vector4d &contact_states) {
    // iterationsBetweenMPC = 30;
    if ((iteration_counter_ % iterations_per_mpc_) == 0) {
        std::bitset<foot_num> stance_map;
        int N = horizon_length_;
        int nx = 13;
        int nu = 0;
        for (int i = 0; i < foot_num; ++i) {
            if (contact_states[i] >= 0 && contact_states[i] <= 1) {
                stance_map[i] = true;
                nu += 3;
            }
        }
        utils::println("nx={}, nu={}", nx, nu);

        trajectory_ = Eigen::MatrixXd::Zero(nx, 36);

        const Eigen::VectorXd &pos = state.position;

        Eigen::Vector3d v_des_robot(vel_xy_des_.x(), vel_xy_des_.y(), 0);
        Eigen::Vector3d v_des_world = omni_mode_ ? v_des_robot : state.rBody.transpose() * v_des_robot;
        utils::println("body height={}", body_height_);
        Eigen::VectorXd traj_initial(nx);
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
                0,                        // v_z
                physics::gravity_acc;     // g

            for (int i = 0; i < 36; i++) {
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
                0,                        // v_z
                physics::gravity_acc;     // g

            for (int i = 0; i < 36; i++) {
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

        // get A and B
        double phi = 0;
        Eigen::Matrix3d inverse_I = quadruped_->inertia().inverse();
        double mass = quadruped_->mass();
        utils::println("inertia={}", quadruped_->inertia());

        Eigen::MatrixXd Ac = Eigen::MatrixXd::Zero(nx, nx);
        Eigen::Matrix3d Rz;
        Rz << std::cos(phi), std::sin(phi), 0, -std::sin(phi), std::cos(phi), 0, 0, 0, 1;
        Ac.block(0, 6, 3, 3) = Rz;
        Ac.block(3, 9, 3, 3).setIdentity();
        // gravity direction is (0, 0, -1)
        Ac(11, 12) = -1;
        Eigen::MatrixXd Bc = Eigen::MatrixXd::Zero(nx, nu);
        Eigen::Vector3d com = quadruped_->centerOfMass();
        int f_idx = 0;
        for (int i = 0; i < foot_num; ++i) {
            if (stance_map[i]) {
                // I w_dot = sum_i{r_i x f_i}
                Bc.block(6, f_idx, 3, 3) = inverse_I * utils::euclideanCross<double>(pFoot[i] - com);
                // sum_i{f_i} + mg = m * a
                Bc.block(9, f_idx, 3, 3) = Eigen::Matrix3d::Identity() / mass;
                f_idx += 3;
            }
        }
        // discretize
        auto [Ad, Bd] = robotics::zeroOrderHold(Ac, Bc, mpc_time_);

        double alpha = 0.1;
        double mu = 0.5;
        double f_max = 100;
        double f_min = 0.1;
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
        std::vector<Eigen::MatrixXd> Ad_list(N, Ad);
        std::vector<Eigen::MatrixXd> Bd_list(N, Bd);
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

        Eigen::MatrixXd H = (B_qp.transpose() * L_diag * B_qp + K_diag);
        Eigen::VectorXd g = B_qp.transpose() * L_diag * (A_qp * xref.col(0) - y);
        // dynamic constraint + force constraint
        int force_constraint_per_horizon = 5 * nu / 3;
        int constraint_num = nx * N + force_constraint_per_horizon * N;
        // int constraint_num = force_constraint_per_horizon * N;
        Eigen::VectorXd ub = Eigen::VectorXd::Zero(constraint_num);
        Eigen::VectorXd lb = Eigen::VectorXd::Zero(constraint_num);
        Eigen::MatrixXd C = Eigen::MatrixXd::Zero(constraint_num, nu * N);
        // dynamic constraint: A_pq*x0 + B_qp*U = xref[1:N]
        C.block(0, 0, nx * N, nu * N) = B_qp;
        lb.segment(0, nx * N) = y - A_qp * xref.col(0);
        ub.segment(0, nx * N) = y - A_qp * xref.col(0);
        // force constraint:
        // f_min <= f_z <= f_max
        // -u *f_z<= f_x <= u*f_z
        // -u *f_z<= f_y <= u*f_z
        // num: 5 * nu / 3 * N
        //  -INF <= f_x - u * f_z <= 0
        //  -INF <= f_y - u * f_z <= 0
        // f_min <=      f_z      <= f_max
        //    0  <= f_x + u * f_z <= INF
        //    0  <= f_y + u * f_z <= INF
        // to matrix:
        // [-INF ] <= [1  0  -u] [f_x] <= [  0  ]
        // [-INF ] <= [0  1  -u] [f_y] <= [  0  ]
        // [f_min] <= [0  0   1] [f_z] <= [f_max]
        // [  0  ] <= [1  0   u]       <= [ INF ]
        // [  0  ] <= [0  1   u]       <= [ INF ]

        Eigen::MatrixXd one_force_matrix = Eigen::MatrixXd::Zero(5, 3);
        one_force_matrix(0, 0) = 1;
        one_force_matrix(0, 2) = -mu;
        one_force_matrix(1, 1) = 1;
        one_force_matrix(1, 2) = -mu;
        one_force_matrix(2, 2) = 1;
        one_force_matrix(3, 0) = 1;
        one_force_matrix(3, 2) = mu;
        one_force_matrix(4, 1) = 1;
        one_force_matrix(4, 2) = mu;
        Eigen::MatrixXd force_c_matrix = Eigen::MatrixXd::Zero(force_constraint_per_horizon, nu);
        Eigen::VectorXd force_lb = Eigen::VectorXd::Zero(force_constraint_per_horizon);
        Eigen::VectorXd force_ub = Eigen::VectorXd::Zero(force_constraint_per_horizon);
        Eigen::Vector<double, 5> lb_val;
        lb_val << -2 * mu * f_max, -2 * mu * f_max, f_min, 0, 0;
        Eigen::Vector<double, 5> ub_val;
        ub_val << 0, 0, f_max, 2 * mu * f_max, 2 * mu * f_max;
        for (int i = 0; i < nu / 3; ++i) {
            force_c_matrix.block(i * 5, i * 3, 5, 3) = one_force_matrix;
            force_lb.segment(i * 5, 5) = lb_val;
            force_ub.segment(i * 5, 5) = ub_val;
        }

        for (int i = 0; i < N; ++i) {
            C.block(nx * N + i * force_constraint_per_horizon, i * nu, force_constraint_per_horizon, nu) =
                force_c_matrix;
            lb.segment(nx * N + i * force_constraint_per_horizon, force_constraint_per_horizon) = force_lb;
            ub.segment(nx * N + i * force_constraint_per_horizon, force_constraint_per_horizon) = force_ub;
        }

        // solve
        OSQPSolverInternal solver(std::move(H), std::move(g),
                                  OSQPSolverInternal::Constraint{std::move(C), std::move(ub), std::move(lb)});
        auto result = solver.solve();
        // solve success, set force
        if (result.x.size()) {
            f_idx = 0;
            Eigen::MatrixXd U = Eigen::MatrixXd::Zero(nu, N);
            std::unordered_map<int, Eigen::Vector3d> force_map;
            for (int i = 0; i < foot_num; ++i) {
                if (stance_map[i]) {
                    force_map[i] = result.x.segment(f_idx, 3);
                    f_idx += 3;
                }
            }
            quadruped_->setFootGeneralizedForce(force_map);
        }
        // for (int i = 0; i < N; ++i) {
        //     U.col(i) = result.x.segment(nu * i, nu);
        // }
        // // validate dynamics
        // Eigen::MatrixXd Xsim = Eigen::MatrixXd::Zero(nx, N + 1);
        // Xsim.col(0) = traj_initial;
        // utils::println("traj_initial={}", traj_initial);
        // for (int i = 0; i < N; ++i) {
        //     Xsim.col(i + 1) = Ad * Xsim.col(i) + Bd * U.col(i);
        //     utils::println("i={}, x={}", i + 1, Xsim.col(i + 1));
        //     VERNON_EXPECT(Xsim.col(i + 1) == xref.col(i + 1), "not satisfy dynamics");
        // }
    }
}

void Locomotion::setupParam(const EstimatedState &state, const MotionInputCommand &command) {
    body_height_ = quadruped_->centerOfMass().z();
    // body_height_ = quadruped_->bodyHeight().z();
    double filter = 0.1;

    yaw_turn_rate_ = command.yaw_turn_rate;
    double x_vel_cmd = command.x_vel_cmd;
    double y_vel_cmd = command.y_vel_cmd;
    // get desire state
    vel_xy_des_.x() = vel_xy_des_.x() * (1 - filter) + x_vel_cmd * filter;
    vel_xy_des_.y() = vel_xy_des_.y() * (1 - filter) + y_vel_cmd * filter;

    rpy_des_(2) = state.rpy(2) + dt_ * yaw_turn_rate_;
}

bool Locomotion::step(const MotionInputCommand &command, const std::bitset<foot_num> &cld_info) {
    auto seResult = quadruped_->estimateCurrentState();

    setupParam(seResult, command);
    // Check if transition to standing
    GaitKind cmd_gait = command.kind;
    // transist to stand or first run
    if (((cmd_gait == GaitKind::Standing) && current_gait_ != GaitKind::Standing) || first_run_) {
        stand_traj_(0) = seResult.position[0];
        stand_traj_(1) = seResult.position[1];
        // body height
        stand_traj_(2) = body_height_;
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

    // direct use quadruped result
    for (int i = 0; i < foot_num; i++) {
        pFoot[i] = quadruped_->footPosition()[i];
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

    Eigen::Vector4d side_sign{-1, 1, -1, 1};
    Eigen::Vector4d interleave_y{-0.08, 0.08, 0.02, -0.02};
    Eigen::Vector4d swingTimeRemaining;
    // float interleave_gain = -0.13;
    double interleave_gain = -0.2;
    // float v_abs = std::fabs(seResult.vBody[0]);
    double v_abs = std::abs(v_des_robot[0]);
    for (int i = 0; i < 4; i++) {

        if (first_swing_[i]) {
            swingTimeRemaining[i] = swingTimes[i];
        } else {
            swingTimeRemaining[i] -= dt_;
        }
        // if(firstSwing[i]) {
        // footSwingTrajectories[i].setHeight(.05);
        // foot_swing_trajectories_[i].setHeight(.06);
        // Eigen::Vector3d offset(0, side_sign[i] * .065, 0);

        // Eigen::Vector3d pRobotFrame = (quadruped_->getHipLocation(i) + offset);

        // pRobotFrame[1] += interleave_y[i] * v_abs * interleave_gain;
        // double stance_time = gait.getCurrentStanceTime(mpc_time_, i);
        // Eigen::Vector3d pYawCorrected =
        //     coordinateRotation(CoordinateAxis::Z, -_yaw_turn_rate * stance_time / 2) * pRobotFrame;

        Eigen::Vector3d des_vel;
        des_vel[0] = vel_xy_des_.x();
        des_vel[1] = vel_xy_des_.y();
        des_vel[2] = 0.0;

        // Eigen::Vector3d Pf =
        //     seResult.position + seResult.rBody.transpose() * (pYawCorrected + des_vel * swingTimeRemaining[i]);

        // double p_rel_max = 0.3f;

        // Using the estimated velocity is correct
        // Vec3<float> des_vel_world = seResult.rBody.transpose() * des_vel;
        // double pfx_rel = seResult.vWorld[0] * (.5 + _parameters->cmpc_bonus_swing) * stance_time +
        //                  .03f * (seResult.vWorld[0] - v_des_world[0]) +
        //                  (0.5f * seResult.position[2] / 9.81f) * (seResult.vWorld[1] * yaw_turn_rate_);

        // float pfy_rel = seResult.vWorld[1] * .5 * stance_time * mpc_time_ +
        //                 .03f * (seResult.vWorld[1] - v_des_world[1]) +
        //                 (0.5f * seResult.position[2] / 9.81f) * (-seResult.vWorld[0] * yaw_turn_rate_);
        // pfx_rel = fminf(fmaxf(pfx_rel, -p_rel_max), p_rel_max);
        // pfy_rel = fminf(fmaxf(pfy_rel, -p_rel_max), p_rel_max);
        // Pf[0] += pfx_rel;
        // Pf[1] += pfy_rel;
        // Pf[2] = -0.003;
        // Pf[2] = 0.0;
        // foot_swing_trajectories_[i].setFinalPosition(Pf);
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
    // check if physics match the gait plan
    for (int i = 0; i < foot_num; ++i) {
        bool cld_match = true;
        if (contactStates[i] >= 0 && contactStates[i] <= 1) {
            cld_match = cld_info[i];
        } else {
            cld_match = !cld_info[i];
        }
        if (!cld_match) {
            return false;
        }
    }
    // solve mpc
    solveConvexMpc(seResult, contactStates);
    ++iteration_counter_;
    Eigen::Vector4d se_contactState(0, 0, 0, 0);
    // M*v_dot + C = M(Kp*(q-q)+Kd*(v-v)) + C
    // v_w = J*v, J \in [3x3] v \in [3x1]
    // for (int foot = 0; foot < foot_num; ++foot) {
    //     double contactState = contactStates[foot];
    //     double swingState = swingStates[foot];
    //     if (swingState > 0) // foot is in swing
    //     {
    //         if (first_swing_[foot]) {
    //             first_swing_[foot] = false;
    //             foot_swing_trajectories_[foot].setInitialPosition(pFoot[foot]);
    //         }
    //         foot_swing_trajectories_[foot].computeSwingTrajectoryBezier(swingState, swingTimes[foot]);

    //         Eigen::Vector3d pDesFootWorld = foot_swing_trajectories_[foot].getPosition();
    //         Eigen::Vector3d vDesFootWorld = foot_swing_trajectories_[foot].getVelocity();
    //         Eigen::Vector3d pDesLeg = seResult.rBody * (pDesFootWorld - seResult.position) -
    //                                   quadruped_->getHipLocation(static_cast<FootId>(foot));
    //         Eigen::Vector3d vDesLeg = seResult.rBody * (vDesFootWorld - seResult.vWorld);

    //         // Update for WBC
    //         // pFoot_des[foot] = pDesFootWorld;
    //         // vFoot_des[foot] = vDesFootWorld;
    //         // aFoot_des[foot] = foot_swing_trajectories_[foot].getAcceleration();

    //         if (!use_wbc_) {
    //             // Update leg control command regardless of the usage of WBIC
    //             ControlCommand cmd;
    //             cmd.pDes = pDesLeg;
    //             cmd.vDes = vDesLeg;
    //             cmd.kpCartesian = Kp;
    //             cmd.kdCartesian = Kd;
    //             quadruped_->legController().setCommand(foot, std::move(cmd));
    //         }
    //     } else // foot is in stance
    //     {
    //         first_swing_[foot] = true;

    //         Eigen::Vector3d pDesFootWorld = foot_swing_trajectories_[foot].getPosition();
    //         Eigen::Vector3d vDesFootWorld = foot_swing_trajectories_[foot].getVelocity();
    //         Eigen::Vector3d pDesLeg = seResult.rBody * (pDesFootWorld - seResult.position) -
    //                                   quadruped_->getHipLocation(static_cast<FootId>(foot));
    //         Eigen::Vector3d vDesLeg = seResult.rBody * (vDesFootWorld - seResult.vWorld);
    //         // cout << "Foot " << foot << " relative velocity desired: " << vDesLeg.transpose() << "\n";

    //         if (!use_wbc_) {
    //             ControlCommand cmd;
    //             cmd.pDes = pDesLeg;
    //             cmd.vDes = vDesLeg;
    //             cmd.kpCartesian = Kp_stance;
    //             cmd.kdCartesian = Kd_stance;
    //             cmd.forceFeedForward = f_ff[foot];
    //             cmd.kdJoint = Eigen::Matrix3d::Identity() * 0.2;

    //             quadruped_->legController().setCommand(foot, std::move(cmd));
    //         } else { // Stance foot damping
    //             ControlCommand cmd;
    //             cmd.pDes = pDesLeg;
    //             cmd.vDes = vDesLeg;
    //             cmd.kpCartesian = 0. * Kp_stance;
    //             cmd.kdCartesian = Kd_stance;
    //             quadruped_->legController().setCommand(foot, std::move(cmd));
    //         }
    //         //            cout << "Foot " << foot << " force: " << f_ff[foot].transpose() << "\n";
    //         se_contactState[foot] = contactState;

    //         // Update for WBC
    //         // Fr_des[foot] = -f_ff[foot];
    //     }
    // }
    return true;
}

LittleDog::LittleDog() : locomotion_(this, 0.02, 1) {
    robotics::URDFLoader loader(vernon_base_dir + "robotics/models/littledog/LittleDog.urdf");
    loader >> *this;
    init_config_ = Eigen::VectorXd::Zero(configLength());
    Eigen::VectorXd &config = init_config_;
    config(0) = 1;
    auto *mutibody = static_cast<physics::MultiBody *>(physics_material.get());
    std::pair<int, int> offset;
    offset = mutibody->stateOffset("front_left_knee");
    config(offset.first) = M_PI / 3;
    offset = mutibody->stateOffset("front_left_hip_pitch");
    config(offset.first) = -M_PI / 6;
    offset = mutibody->stateOffset("front_right_knee");
    config(offset.first) = M_PI / 3;
    offset = mutibody->stateOffset("front_right_hip_pitch");
    config(offset.first) = -M_PI / 6;

    offset = mutibody->stateOffset("back_left_knee");
    config(offset.first) = -M_PI / 3;
    offset = mutibody->stateOffset("back_left_hip_pitch");
    config(offset.first) = M_PI / 6;
    offset = mutibody->stateOffset("back_right_knee");
    config(offset.first) = -M_PI / 3;
    offset = mutibody->stateOffset("back_right_hip_pitch");
    config(offset.first) = M_PI / 6;
    setStateVector(config, Eigen::VectorXd::Zero(degreeOfFreedom()));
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
    VERNON_EXPECT(joint != nullptr, "foot id should be in range of 0 ~ 3.");
    return joint->frame().worldOrigin().cast<double>();
}

Eigen::Vector3d LittleDog::getFootToePosition(FootId id) const {
    const kinematics::RevolauteJoint *knee_joint = nullptr;
    const kinematics::RevolauteJoint *hip_pitch_joint = nullptr;
    const kinematics::RevolauteJoint *hip_roll_joint = nullptr;
    robotics::ReferenceFrame ref_frame;
    switch (id) {
    case FootId::FrontLeft: {
        ref_frame = getReferenceFrame("front_left_foot_center");
        knee_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("front_left_knee"));
        // hip_pitch_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("front_left_hip_pitch"));
        // hip_roll_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("front_left_hip_roll"));
        break;
    }
    case FootId::FrontRight: {
        ref_frame = getReferenceFrame("front_right_foot_center");
        knee_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("front_right_knee"));
        // hip_pitch_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("front_right_hip_pitch"));
        // hip_roll_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("front_right_hip_roll"));
        break;
    }
    case FootId::BackLeft: {
        ref_frame = getReferenceFrame("back_left_foot_center");
        knee_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("back_left_knee"));
        // hip_pitch_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("back_left_hip_pitch"));
        // hip_roll_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("back_left_hip_roll"));
        break;
    }
    case FootId::BackRight: {
        ref_frame = getReferenceFrame("back_right_foot_center");
        knee_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("back_right_knee"));
        // hip_pitch_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("back_right_hip_pitch"));
        // hip_roll_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("back_right_hip_roll"));
        break;
    }
    default:
        break;
    }
    return knee_joint->mapFromLocalToWorldPosition(ref_frame.xyz.cast<float>()).cast<double>();
}

Option<FootId> LittleDog::getFootId(const std::string &foot_name) const {
    if (foot_name == "front_left_lower_leg") {
        return FootId::FrontLeft;
    } else if (foot_name == "front_right_lower_leg") {
        return FootId::FrontRight;
    } else if (foot_name == "back_left_lower_leg") {
        return FootId::BackLeft;
    } else if (foot_name == "back_right_lower_leg") {
        return FootId::BackRight;
    }
    return std::nullopt;
}

const std::array<Eigen::Vector3d, foot_num> &LittleDog::footPosition() const { return foot_pos_; }

void LittleDog::update(const std::vector<ObjectCollision> &collisions) {
    std::bitset<foot_num> cld_info;

    for (auto &collision : collisions) {
        utils::println("obj a={}, obj b={}", collision.sub_obj_a->name(), collision.sub_obj_b->name());
        if (auto fid = getFootId(collision.sub_obj_a->name())) {
            // for (auto &result : collision.results) {
            //     if (result.second.collision()) {
            //         foot_pos_.at(static_cast<int>(fid.value())) = result.second.witness_a.cast<double>();
            //         utils::println("fid={}, foot pos={}", static_cast<int>(fid.value()),
            //                        foot_pos_.at(static_cast<int>(fid.value())));
            //     }
            // }
            cld_info[static_cast<int>(fid.value())] = true;
        } else if (auto fid = getFootId(collision.sub_obj_b->name())) {
            // for (auto &result : collision.results) {
            //     if (result.second.collision()) {
            //         foot_pos_.at(static_cast<int>(fid.value())) = result.second.witness_b.cast<double>();
            //     }
            // }
            cld_info[static_cast<int>(fid.value())] = true;
        }
    }
    for (int i = 0; i < foot_num; ++i) {
        // utils::println("fid={}, foot toe pos={}", i, getFootToePosition(static_cast<FootId>(i)));
        foot_pos_[i] = getFootToePosition(static_cast<FootId>(i));
    }

    auto *mutibody = static_cast<physics::MultiBody *>(physics_material.get());

    mutibody->updateCurrentState();

    MotionInputCommand cmd;
    cmd.kind = GaitKind::Standing;
    // cmd.x_vel_cmd = 1.0;
    // mutibody->generalizedForce().setZero();
    if (!locomotion_.step(cmd, cld_info)) {
        mutibody->generalizedForce().setZero();
    }
    utils::println("gf = {}", mutibody->generalizedForce());
}

void LittleDog::setFootGeneralizedForce(const std::unordered_map<int, Eigen::Vector3d> &force_map) {
    auto *mutibody = static_cast<physics::MultiBody *>(physics_material.get());
    int dof = mutibody->degreeOfFreedom();
    int config_len = configLength();
    Eigen::VectorXd reaction_generalized_force = Eigen::VectorXd::Zero(dof);
    Eigen::VectorXd pd_force = Eigen::VectorXd::Zero(dof);
    for (auto &id_force : force_map) {
        int id = id_force.first;
        FootId foot_id = static_cast<FootId>(id);
        const Eigen::Vector3d &force = id_force.second;
        const kinematics::RevolauteJoint *knee_joint = nullptr;
        const kinematics::RevolauteJoint *hip_pitch_joint = nullptr;
        const kinematics::RevolauteJoint *hip_roll_joint = nullptr;
        switch (foot_id) {
        case FootId::FrontLeft: {
            knee_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("front_left_knee"));
            hip_pitch_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("front_left_hip_pitch"));
            hip_roll_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("front_left_hip_roll"));
            break;
        }
        case FootId::FrontRight: {
            knee_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("front_right_knee"));
            hip_pitch_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("front_right_hip_pitch"));
            hip_roll_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("front_right_hip_roll"));
            break;
        }
        case FootId::BackLeft: {
            knee_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("back_left_knee"));
            hip_pitch_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("back_left_hip_pitch"));
            hip_roll_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("back_left_hip_roll"));
            break;
        }
        case FootId::BackRight: {
            knee_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("back_right_knee"));
            hip_pitch_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("back_right_hip_pitch"));
            hip_roll_joint = dynamic_cast<const kinematics::RevolauteJoint *>(getJoint("back_right_hip_roll"));
            break;
        }
        default:
            break;
        }
        // knee foot force
        Eigen::Vector3d r_i =
            knee_joint->frame().mapFromWorldToLocalPosition(foot_pos_[id].cast<float>()).cast<double>();
        Eigen::Vector<double, 6> knee_foot_force;
        knee_foot_force.segment(3, 3) =
            knee_joint->frame().mapFromWorldToLocalVector(force.cast<float>()).cast<double>();
        knee_foot_force.segment(0, 3) = utils::euclideanCross(r_i) * knee_foot_force.segment(3, 3);

        const Eigen::MatrixXd &J = mutibody->jacobian(knee_joint->joint_id);
        reaction_generalized_force += (J.transpose() * knee_foot_force);
    }
    // Eigen::MatrixXd Kp = Eigen::MatrixXd::Zero(dof, dof);
    // Eigen::MatrixXd Kd = Eigen::MatrixXd::Zero(dof, dof);
    // for (int i = 0; i < dof; ++i) {
    //     Kp(i, i) = 100;
    // }
    // Kd.diagonal() = Eigen::VectorXd::Constant(10, dof);
    Eigen::VectorXd cfg = Eigen::VectorXd::Zero(dof);
    Eigen::VectorXd init_cfg = Eigen::VectorXd::Zero(dof);
    double Kp = 0.4;
    double Kd = 0.01;
    Eigen::VectorXd gv = mutibody->generalizedVelocity();
    Eigen::MatrixXd Mterm = Eigen::MatrixXd::Zero(dof, dof);
    Mterm.block(6, 6, dof - 6, dof - 6) = mutibody->inertiaTerm().block(6, 6, dof - 6, dof - 6);
    gv.segment(0, 6).setZero();
    // Eigen::Quaterniond quat(cur_cfg(0), cur_cfg(1), cur_cfg(2), cur_cfg(3));
    // cfg.segment(0, 3) = utils::getEulerFromQuaternion(quat);
    cfg.segment(6, dof - 6) = mutibody->configurationState().segment(7, config_len - 7);
    init_cfg.segment(6, dof - 6) = init_config_.segment(7, config_len - 7);
    pd_force = (Kd * (-gv) + Kp * (init_cfg - cfg));
    mutibody->generalizedForce() = pd_force + mutibody->CTerm() - reaction_generalized_force;
    mutibody->generalizedForce().segment(0, 6).setZero();
    // mutibody->generalizedForce() = mutibody->CTerm();
    // utils::println("pd_force={}", pd_force);
}

Eigen::Vector3d LittleDog::bodyHeight() const { return getLink("body")->frame().worldOrigin().cast<double>(); }

EstimatedState LittleDog::estimateCurrentState() const {
    Eigen::VectorXd x = getStateVector();
    int dof = degreeOfFreedom();
    int config_len = configLength();
    Eigen::Matrix3d rbody = getLink("body")->frame().worldAxis().cast<double>();
    Eigen::Vector3d com = centerOfMass();
    Eigen::Vector3d rpy = rbody.eulerAngles(0, 1, 2);
    rpy(0) = 0;
    rpy(1) = 0;
    // Eigen::Vector3d rpy(0, 0, 0);
    return EstimatedState{
        x.segment(0, config_len), x.segment(config_len, dof), std::move(rbody), com, com, std::move(rpy)};
}
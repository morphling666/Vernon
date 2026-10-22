#ifndef LITTLE_DOG_H
#define LITTLE_DOG_H
#include "controller.h"
#include "foot_swing_traj.h"
#include "gait.h"
#include "robotics/robot.h"
#include <bitset>
using namespace vernon;

inline constexpr int foot_num = 4;
class LittleDog;

struct EstimatedState {
    Eigen::VectorXd configuration;
    Eigen::VectorXd generalized_velocity;
    Eigen::Matrix3d rBody;
    Eigen::Vector3d vWorld;
    Eigen::Vector3d position;
    // roll,pitch,yaw
    Eigen::Vector3d rpy;
};

enum class GaitKind { Standing, Walking, GaitNum };

struct MotionInputCommand {
    GaitKind kind{GaitKind::Standing};
    double yaw_turn_rate{0};
    double x_vel_cmd{0};
    double y_vel_cmd{0};
};

class Locomotion {
public:
    Locomotion(LittleDog *quadruped, double dt, int iterations_per_mpc);
    /// \brief if collision info is not match with gait info, skip this step and return false
    bool step(const MotionInputCommand &command, const std::bitset<foot_num> &cld_info);

private:
    void setupParam(const EstimatedState &state, const MotionInputCommand &command);
    void solveConvexMpc(const EstimatedState &state, const Eigen::Vector4d &contact_states);
    void setupMpc(int horizon, double dt);
    double dt_;
    double mpc_time_;
    int iterations_per_mpc_;
    int horizon_length_;
    bool first_run_{true};
    bool omni_mode_{false};
    std::array<OffsetDurationGait, static_cast<int>(GaitKind::GaitNum)> gaits_;
    GaitKind current_gait_{GaitKind::Standing};
    // [pos, rpy]
    Eigen::Vector<double, 6> stand_traj_{Eigen::Vector<double, 6>::Zero()};
    // [x, y, yaw]
    Eigen::Vector3d world_position_desired_{Eigen::Vector3d::Zero()};

    double yaw_turn_rate_{0};
    Eigen::Vector3d rpy_des_{Eigen::Vector3d::Zero()};
    Eigen::Vector2d vel_xy_des_{Eigen::Vector2d::Zero()};

    Eigen::Vector3d rpy_comp_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d rpy_int_{Eigen::Vector3d::Zero()};

    Eigen::Vector3d body_desire_pos_;
    Eigen::Vector3d body_desire_vel_;
    Eigen::Vector3d body_desire_acc_;
    Eigen::MatrixXd trajectory_;
    int iteration_counter_{0};

    std::array<Eigen::Vector3d, foot_num> pFoot_des;
    std::array<Eigen::Vector3d, foot_num> vFoot_des;
    std::array<Eigen::Vector3d, foot_num> aFoot_des;

    std::array<Eigen::Vector3d, foot_num> pFoot;

    std::array<Eigen::Vector3d, foot_num> f_ff;
    // swing time per foot
    Eigen::Vector4d swingTimes;

    LittleDog *quadruped_{nullptr};
    double body_height_;
    std::bitset<foot_num> first_swing_;
    std::array<FootSwingTrajectory<double>, foot_num> foot_swing_trajectories_;
    // disable with whole body control
    bool use_wbc_{false};
};

enum class FootId { FrontLeft, FrontRight, BackLeft, BackRight };

/// \brief little dog, foot id 0~3 will be FL,FR, BL, BR
class LittleDog : public robotics::Robot {
public:
    /// Spawns the robot in `world`, which must outlive it.
    explicit LittleDog(world::World &world);
    /// \brief hip location
    Eigen::Vector3d getHipLocation(FootId foot_id) const;
    Eigen::Vector3d getContact(FootId foot_id) const;
    Eigen::Vector3d bodyHeight() const;

    void setFootGeneralizedForce(const std::unordered_map<int, Eigen::Vector3d> &force_map);

    void update(const std::vector<physics::ColliderContact> &contacts) override;

    [[nodiscard]] const std::array<Eigen::Vector3d, foot_num> &footPosition() const;
    [[nodiscard]] EstimatedState estimateCurrentState() const;
    /// \brief get foot toe position
    [[nodiscard]] Eigen::Vector3d getFootToePosition(FootId id) const;

    LegController &legController() { return controller_; }

private:
    [[nodiscard]] Option<FootId> getFootId(const std::string &foot_name) const;
    /// The bone of the link named `name`.
    [[nodiscard]] int linkBone(const std::string &name) const;

    Eigen::VectorXd init_config_;
    Locomotion locomotion_;
    LegController controller_;
    // toe position of each leg
    std::array<Eigen::Vector3d, foot_num> foot_pos_;
};

#endif
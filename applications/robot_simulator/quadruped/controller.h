#ifndef CONTROLLER_H
#define CONTROLLER_H
#include <Eigen/Eigen>

struct ControlCommand {
    Eigen::Vector3d tauFeedForward{Eigen::Vector3d::Zero()};
    Eigen::Vector3d forceFeedForward{Eigen::Vector3d::Zero()};
    Eigen::Vector3d qDes{Eigen::Vector3d::Zero()};
    Eigen::Vector3d qdDes{Eigen::Vector3d::Zero()};
    Eigen::Vector3d pDes{Eigen::Vector3d::Zero()};
    Eigen::Vector3d vDes{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d kpCartesian{Eigen::Matrix3d::Identity()};
    Eigen::Matrix3d kdCartesian{Eigen::Matrix3d::Identity()};
    Eigen::Matrix3d kpJoint{Eigen::Matrix3d::Identity()};
    Eigen::Matrix3d kdJoint{Eigen::Matrix3d::Identity()};
};

struct InputData {
    Eigen::Vector3d pos;
    Eigen::Vector3d vel;
    Eigen::Matrix3d J;
};

struct OutputData {
    std::array<double, 4> tau_abad_ff;
    std::array<double, 4> tau_hip_ff;
    std::array<double, 4> tau_knee_ff;
};

class LegController {
public:
    LegController() = default;
    void setCommand(int fid, ControlCommand cmd);
    OutputData update(const std::array<InputData, 4> &datas);
    Eigen::Vector3d position(int i) const { return Eigen::Vector3d::Zero(); }

private:
    std::array<ControlCommand, 4> foot_commands_;
};

#endif
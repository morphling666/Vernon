#include "py_robot.h"
#include "robotics/robot.h"
#include "robotics/urdf_loader.h"

namespace vernon {

PyRobot::PyRobot() : PyObject("") { object_ = std::make_shared<robotics::Robot>(); }

void PyRobot::importFromURDF(const std::string &path, int flag) {
    robotics::URDFLoader loader(path, static_cast<robotics::RobotBaseType>(flag));
    auto *robot = static_cast<robotics::Robot *>(object_.get());
    loader >> *robot;
}

Eigen::MatrixXd PyRobot::computeJointTorqueRegressor(const Eigen::Ref<const Eigen::VectorXd> &q,
                                                     const Eigen::Ref<const Eigen::VectorXd> &v,
                                                     const Eigen::Ref<const Eigen::VectorXd> &vdot) {
    auto *robot = static_cast<robotics::Robot *>(object_.get());
    return robot->computeJointTorqueRegressor(q, v, vdot);
}

} // namespace vernon
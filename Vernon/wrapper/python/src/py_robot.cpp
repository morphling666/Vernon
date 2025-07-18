#include "py_robot.h"
#include "robotics/urdf_loader.h"

namespace vernon {

PyRobot::PyRobot() {}

void PyRobot::importFromURDF(const std::string &path, int flag) {
    robotics::URDFLoader loader(path, static_cast<robotics::RobotBaseType>(flag));
    loader >> robot_;
}

} // namespace vernon
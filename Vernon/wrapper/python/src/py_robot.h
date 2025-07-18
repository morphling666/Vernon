#ifndef VERNON_PYTHON_APPLICATION_H
#define VERNON_PYTHON_APPLICATION_H

#include "env.h"
#include "robotics/robot.h"

namespace vernon {

class PyRobot {
public:
    PyRobot();
    void importFromURDF(const std::string &path, int flags = 0);

private:
    robotics::Robot robot_;
};

} // namespace vernon

#endif
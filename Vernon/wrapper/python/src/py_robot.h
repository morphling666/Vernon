#ifndef VERNON_PYTHON_ROBOT_H
#define VERNON_PYTHON_ROBOT_H

#include "py_object.h"

namespace vernon {

class PyRobot : public PyObject {
public:
    PyRobot();
    void importFromURDF(const std::string &path, int flags = 0);
};

} // namespace vernon

#endif
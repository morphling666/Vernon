#ifndef VERNON_PYTHON_ROBOT_H
#define VERNON_PYTHON_ROBOT_H

#include "py_object.h"

namespace vernon {

class PyRobot : public PyObject {
public:
    PyRobot();
    void importFromURDF(const std::string &path, int flags = 0);
    /// \brief compute joint torque regressor (Y regressor)
    Eigen::MatrixXd computeJointTorqueRegressor(const Eigen::Ref<const Eigen::VectorXd> &q,
                                                const Eigen::Ref<const Eigen::VectorXd> &v,
                                                const Eigen::Ref<const Eigen::VectorXd> &vdot);
};

} // namespace vernon

#endif
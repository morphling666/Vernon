#ifndef VERNON_PYTHON_ROBOT_H
#define VERNON_PYTHON_ROBOT_H

#include "api/generated/vernon_engine_api.h"
#include "robotics/robot.h"
#include "world/world.h"
#include <memory>

namespace vernon {

/// A robot in a world, where viewports of it draw it, or without one in an undrawn world of its own. The world must
/// outlive the robot, which destroys its entities in it.
class PyRobot {
public:
    explicit PyRobot(const VernonEngineWorld *world = nullptr);
    ~PyRobot();
    PyRobot(const PyRobot &) = delete;
    PyRobot &operator=(const PyRobot &) = delete;

    void loadPrefab(const std::string &asset_id);
    int degreeOfFreedom() { return robot().degreeOfFreedom(); }
    int configLength() { return robot().configLength(); }
    /// \brief compute joint torque regressor (Y regressor)
    Eigen::MatrixXd computeJointTorqueRegressor(const Eigen::Ref<const Eigen::VectorXd> &q,
                                                const Eigen::Ref<const Eigen::VectorXd> &v,
                                                const Eigen::Ref<const Eigen::VectorXd> &vdot);

private:
    robotics::Robot &robot();

    // Null when the robot is in a given world.
    std::unique_ptr<world::World> own_world_;
    world::World *world_;
    std::unique_ptr<robotics::Robot> robot_;
};

} // namespace vernon

#endif

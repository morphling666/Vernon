#include "py_robot.h"
#include "api/generated/vernon_api_cpp.h"
#include "py_allowed.h"
#include "py_world.h"
#include "robotics/robot_assets.h"
#include "scene/transform_hierarchy.h"
#include <stdexcept>

namespace vernon {

PyRobot::PyRobot(const api::python::World *world) {
    if (world != nullptr) {
        world_ = &worldOf(*world);
        return;
    }
    own_world_ = std::make_unique<world::World>();
    own_world_->addDerivation<TransformHierarchy>();
    world_ = own_world_.get();
}

PyRobot::~PyRobot() {
    if (robot_ != nullptr && own_world_ == nullptr) {
        const world::Entity root = robot_->root();
        robot_.reset();
        world_->destroy(root).expect("a robot's root lives until the robot goes");
    }
}

void PyRobot::importFromURDF(const std::string &path, int flag) {
    if (robot_) {
        throw std::runtime_error("the robot is already imported");
    }
    requireAllowed(world::checkStructural(*world_));
    // Matches `BaseJointType` in engine/robotics/joint.py.
    constexpr int floating_base = 1;
    const robotics::RobotOptions options{flag == floating_base ? JointType::Free : JointType::Fixed};
    auto root = robotics::spawnRobot(*world_, path, options);
    if (!root) {
        throw std::runtime_error(root.unwrap_err());
    }
    robot_ = std::make_unique<robotics::Robot>(*world_, root.unwrap());
}

robotics::Robot &PyRobot::robot() {
    if (!robot_) {
        throw std::runtime_error("no robot is imported");
    }
    return *robot_;
}

Eigen::MatrixXd PyRobot::computeJointTorqueRegressor(const Eigen::Ref<const Eigen::VectorXd> &q,
                                                     const Eigen::Ref<const Eigen::VectorXd> &v,
                                                     const Eigen::Ref<const Eigen::VectorXd> &vdot) {
    return robot().computeJointTorqueRegressor(q, v, vdot);
}

} // namespace vernon

#include "env.h"
#include "physics_engine/multibody.h"
#include "robotics/robot.h"
#include "robotics/urdf_loader.h"
#include <gtest/gtest.h>
using namespace vernon;
using namespace vernon::robotics;

TEST(URDFTest, URDFLoader) {
    // test urdf files
    URDFLoader acrobot_loader(vernon_base_dir + "assets/builtin/robotics/urdf/acrobot/Acrobot.urdf");
    URDFLoader double_pendulum_loader(vernon_base_dir + "assets/builtin/robotics/urdf/double_pendulum/"
                                                        "double_pendulum.urdf");
    URDFLoader cartpole_loader(vernon_base_dir + "assets/builtin/robotics/urdf/cartpole/cartpole.urdf");
    URDFLoader little_dog_loader(vernon_base_dir + "assets/builtin/robotics/urdf/littledog/LittleDog.urdf");
}

#include "tests/common.h"

class RobotTest : public AppTestEnvironment {};

TEST_F(RobotTest, LittleDog) {
    URDFLoader acrobot_loader(vernon_base_dir + "assets/builtin/robotics/urdf/acrobot/Acrobot.urdf");
    URDFLoader little_dog_loader(vernon_base_dir + "assets/builtin/robotics/urdf/littledog/LittleDog.urdf");
    Robot robot("test_bot");
    acrobot_loader >> robot;
    std::cout << "dof=" << robot.degreeOfFreedom() << std::endl;
    auto *multibody = static_cast<physics::MultiBody *>(robot.physicsBody());
    Eigen::VectorXd q = Eigen::VectorXd::Zero(robot.configLength());
    q(0) = 1;
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(robot.degreeOfFreedom());
    Eigen::VectorXd gv_dot = Eigen::VectorXd::Zero(robot.degreeOfFreedom());
    multibody->step(0.02);
    std::cout << "Y=" << robot.computeJointTorqueRegressor(q, gv, gv_dot) << std::endl;
}

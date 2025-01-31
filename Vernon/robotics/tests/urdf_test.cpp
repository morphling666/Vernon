#include "env.h"
#include "physics_engine/multibody.h"
#include "robotics/controller/linear_quadratic_regulator.h"
#include "robotics/robot.h"
#include "robotics/urdf_loader.h"
#include <gtest/gtest.h>
using namespace Vernon::Robotics;

// TODO: fix loader error
TEST(URDFTest, URDFLoader) {
    // Robot robot(Vernon::vernon_base_dir + "robotics/models/double_pendulum.urdf");
    // Robot robot("/Users/yuanxinyu/Vernon/robotics/models/cartpole.urdf");
}

TEST(LQRTest, Multibody) {
    URDFLoader loader(Vernon::vernon_base_dir + "robotics/models/Acrobot.urdf");
    std::shared_ptr<Robot> robot = std::make_shared<Robot>();
    loader >> *robot;
    auto multibody = static_cast<Vernon::PhysicsEngine::MultiBody *>(robot->physicsMaterial());
    std::shared_ptr<LinearQuadraticRegulator<Vernon::PhysicsEngine::MultiBody>> controller =
        std::make_shared<LinearQuadraticRegulator<Vernon::PhysicsEngine::MultiBody>>(multibody);
    controller->setAffineSystem();
    controller->setTargetPosition();
    EXPECT_NO_THROW(controller->step());
    std::cout << "LQR_force = " << multibody->generalizedForce() << std::endl;
}
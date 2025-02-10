#include "arch/ui_system/application.h"
#include "env.h"
#include "physics_engine/multibody.h"
#include "robotics/controller/linear_quadratic_regulator.h"
#include "robotics/robot.h"
#include "robotics/urdf_loader.h"
#include <gtest/gtest.h>
using namespace Vernon;
using namespace Vernon::Robotics;

class LQRTest : public testing::Test {
protected:
    // You can remove any or all of the following functions if their bodies would
    // be empty.
    LQRTest() : app("Test", 1024, 1024) {}
    Application app;
};

TEST_F(LQRTest, InfiniteLQR) {
    URDFLoader loader(vernon_base_dir + "robotics/models/Acrobot.urdf");
    std::shared_ptr<Robot> robot = std::make_shared<Robot>();
    loader >> *robot;
    auto multibody = static_cast<PhysicsEngine::MultiBody *>(robot->physicsMaterial());
    std::shared_ptr<LinearQuadraticRegulator<PhysicsEngine::MultiBody>> controller =
        std::make_shared<LinearQuadraticRegulator<PhysicsEngine::MultiBody>>(multibody);
    controller->setAffineSystem();
    controller->setTargetPosition();
    EXPECT_NO_THROW(controller->step());
    std::cout << "LQR_force = " << multibody->generalizedForce() << std::endl;
}
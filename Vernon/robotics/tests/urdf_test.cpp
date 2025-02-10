#include "env.h"
#include "robotics/urdf_loader.h"
#include <gtest/gtest.h>
using namespace Vernon;
using namespace Vernon::Robotics;

TEST(URDFTest, URDFLoader) {
    // test urdf files
    URDFLoader acrobot_loader(vernon_base_dir + "robotics/models/Acrobot.urdf");
    URDFLoader double_pendulum_loader(vernon_base_dir + "robotics/models/double_pendulum.urdf");
    URDFLoader cartpole_loader(vernon_base_dir + "robotics/models/cartpole.urdf");
    URDFLoader little_dog_loader(vernon_base_dir + "robotics/models/littledog/LittleDog.urdf");
}

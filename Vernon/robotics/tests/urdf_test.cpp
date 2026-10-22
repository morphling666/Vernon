#include "env.h"
#include "physics_engine/articulation.h"
#include "physics_engine/physics_components.h"
#include "robotics/robot.h"
#include "robotics/urdf_loader.h"
#include "scene/transform_hierarchy.h"
#include "tests/common.h"
#include "world/name.h"
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>

using namespace vernon;
using namespace vernon::robotics;

namespace {

const std::string urdf_dir = vernon_base_dir + "assets/builtin/robotics/urdf/";

class URDFTest : public AppTestEnvironment {
protected:
    URDFTest() { world_.addView<TransformHierarchy>(); }

    std::unique_ptr<Robot> spawn(const std::filesystem::path &path) {
        auto root = URDFLoader(path).spawn(world_);
        EXPECT_TRUE(root) << root.unwrap_err();
        return root ? std::make_unique<Robot>(world_, root.unwrap()) : nullptr;
    }

    world::World world_;
};

TEST_F(URDFTest, BuiltinRobotsSpawn) {
    for (const char *file : {"acrobot/Acrobot.urdf", "double_pendulum/double_pendulum.urdf", "cartpole/cartpole.urdf",
                             "littledog/LittleDog.urdf"}) {
        SCOPED_TRACE(file);
        EXPECT_NE(spawn(urdf_dir + file), nullptr);
    }
}

TEST_F(URDFTest, LinksFollowTheirJoints) {
    const auto robot = spawn(urdf_dir + "acrobot/Acrobot.urdf");
    ASSERT_NE(robot, nullptr);
    ASSERT_EQ(robot->degreeOfFreedom(), 2);
    Eigen::VectorXd q = Eigen::VectorXd::Zero(robot->configLength());
    q(robot->stateOffset("shoulder").first) = EIGEN_PI / 2;
    robot->setStateVector(q, Eigen::VectorXd::Zero(robot->degreeOfFreedom()));

    // The elbow stays at rest in the upper link while the lower link turns in it.
    const world::Entity elbow = robot->part("elbow").expect("the joint spawns");
    ASSERT_TRUE(world_.has<physics::Joint>(elbow));
    EXPECT_EQ(robot->boneOf(elbow).expect("the joint is in a link"), robot->jointBone("shoulder"));
    EXPECT_TRUE(robot->worldPose(elbow)
                    .expect("the joint is posed")
                    .translation()
                    .isApprox(Eigen::Vector3d(-1.0, 0.25, 0.0), 1e-6));

    const Option<world::Entity> hand = robot->part("hand");
    ASSERT_TRUE(hand);
    // The shoulder turns about y, swinging the arm hanging along -z over to -x.
    EXPECT_TRUE(robot->worldPose(*hand)
                    .expect("the hand is posed")
                    .translation()
                    .isApprox(Eigen::Vector3d(-3.1, 0.25, 0.0), 1e-6));
}

TEST_F(URDFTest, CollidersLieAlongTheirURDFAxes) {
    const auto robot = spawn(urdf_dir + "acrobot/Acrobot.urdf");
    ASSERT_NE(robot, nullptr);
    const Option<world::Entity> collider = robot->part("upper_link_collision");
    ASSERT_TRUE(collider);
    EXPECT_EQ(robot->boneOf(*collider).expect("the collider is in a link"), robot->jointBone("shoulder"));
    const auto shape = world_.get<physics::Collider>(*collider);
    ASSERT_TRUE(shape);
    const auto *capsule = std::get_if<geometry::Capsule3f>(&shape->get().shape);
    ASSERT_NE(capsule, nullptr);
    EXPECT_FLOAT_EQ(capsule->radius(), 0.05F);

    const LinkPose pose = robot->worldPose(*collider).expect("the collider is posed");
    EXPECT_TRUE(pose.translation().isApprox(Eigen::Vector3d(0.0, 0.15, -0.5), 1e-6));
    const Eigen::Vector3d axis = pose.linear() * capsule->direction().cast<f64>();
    EXPECT_TRUE(axis.isApprox(Eigen::Vector3d(0.0, 0.0, 1.1), 1e-6)) << axis.transpose();
}

TEST_F(URDFTest, InertialRpyRotatesTheInertiaIntoTheLinkAxes) {
    const std::filesystem::path path = std::filesystem::temp_directory_path() / "vernon_inertial_rpy.urdf";
    std::ofstream(path) << R"(<?xml version="1.0"?>
<robot name="spinner">
  <link name="body">
    <inertial>
      <origin xyz="0 0 0.5" rpy="0 0 1.5707963267948966"/>
      <mass value="2"/>
      <inertia ixx="1" ixy="0" ixz="0" iyy="2" iyz="0" izz="3"/>
    </inertial>
  </link>
</robot>
)";
    const auto robot = spawn(path);
    ASSERT_NE(robot, nullptr);
    std::filesystem::remove(path);
    const auto inertia = world_.get<physics::BodyInertia>(robot->part("body").expect("the link spawns"));
    ASSERT_TRUE(inertia);
    EXPECT_DOUBLE_EQ(inertia->get().mass, 2.0);
    EXPECT_TRUE(inertia->get().center.isApprox(Eigen::Vector3d(0.0, 0.0, 0.5)));
    // A quarter turn about z swaps the x and y moments.
    EXPECT_TRUE(inertia->get().rotational.isApprox(Eigen::Vector3d(2.0, 1.0, 3.0).asDiagonal().toDenseMatrix(), 1e-6))
        << inertia->get().rotational;
}

TEST_F(URDFTest, LittleDogFloatsWithFeetOnItsLowerLegs) {
    const auto robot = spawn(urdf_dir + "littledog/LittleDog.urdf");
    ASSERT_NE(robot, nullptr);
    EXPECT_EQ(robot->degreeOfFreedom(), 6 + 12);
    int colliders = 0;
    world_.each<physics::Collider>(
        [&](world::Entity entity, const physics::Collider &) { colliders += robot->boneOf(entity) ? 1 : 0; });
    EXPECT_EQ(colliders, 8);
    const world::Entity foot = robot->part("front_left_foot_center").expect("the foot frame spawns");
    const world::Entity leg = robot->part("front_left_lower_leg").expect("the leg spawns");
    EXPECT_EQ(robot->boneOf(foot).expect("the foot frame is in a link"), robot->boneOf(leg).expect("a link"));
}

TEST_F(URDFTest, AFailedSpawnLeavesNothingInTheWorld) {
    const std::filesystem::path path = std::filesystem::temp_directory_path() / "vernon_missing_child.urdf";
    std::ofstream(path) << R"(<?xml version="1.0"?>
<robot name="broken">
  <link name="body">
    <inertial>
      <mass value="1"/>
      <inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/>
    </inertial>
  </link>
  <joint name="hinge" type="revolute">
    <parent link="body"/>
    <child link="ghost"/>
    <axis xyz="0 0 1"/>
  </joint>
</robot>
)";
    auto root = URDFLoader(path).spawn(world_);
    std::filesystem::remove(path);
    ASSERT_FALSE(root);
    EXPECT_NE(root.unwrap_err().find("ghost"), std::string::npos) << root.unwrap_err();
    int parts = 0;
    world_.each<world::Name>([&](world::Entity, const world::Name &) { ++parts; });
    EXPECT_EQ(parts, 0);
    auto valid = world_.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();
}

} // namespace

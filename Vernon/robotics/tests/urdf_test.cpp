#include "env.h"
#include "physics_engine/articulation.h"
#include "physics_engine/physics_components.h"
#include "physics_engine/prefab_physics.h"
#include "robotics/robot.h"
#include "robotics/robot_assets.h"
#include "scene/transform_hierarchy.h"
#include "tests/common.h"
#include "world/name.h"

#include <nlohmann/json.hpp>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>

using namespace vernon;
using namespace vernon::robotics;

namespace {

const std::string urdf_dir = vernon_base_dir + "assets/builtin/robotics/urdf/";

class TemporaryRoot {
public:
    TemporaryRoot() {
        static std::atomic<u64> counter{0};
        const auto suffix = std::chrono::steady_clock::now().time_since_epoch().count();
        path = std::filesystem::temp_directory_path() /
               ("vernon_urdf_" + std::to_string(suffix) + "_" + std::to_string(counter++));
        std::filesystem::create_directories(path);
    }
    TemporaryRoot(const TemporaryRoot &) = delete;
    TemporaryRoot &operator=(const TemporaryRoot &) = delete;
    TemporaryRoot(TemporaryRoot &&) = delete;
    TemporaryRoot &operator=(TemporaryRoot &&) = delete;
    ~TemporaryRoot() { std::filesystem::remove_all(path); }

    std::filesystem::path write(const std::string &name, const std::string &contents) const {
        std::ofstream(path / name) << contents;
        return path / name;
    }

    std::filesystem::path path;
};

/// Two links hanging from the world by hips, with a knee below one, the hip_a and knee transmissions geared by 2 and
/// the knee's effort 10.
const char *const legs_urdf = R"(<?xml version="1.0"?>
<robot name="legs">
  <link name="a"><inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1"/></inertial></link>
  <link name="b"><inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1"/></inertial></link>
  <link name="shin"><inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1"/></inertial></link>
  <joint name="hip_a" type="continuous"><parent link="world"/><child link="a"/><axis xyz="0 1 0"/></joint>
  <joint name="hip_b" type="continuous"><parent link="world"/><child link="b"/><axis xyz="0 1 0"/></joint>
  <joint name="knee" type="revolute">
    <parent link="a"/><child link="shin"/><axis xyz="0 1 0"/>
    <limit lower="-1" upper="1" effort="10"/>
  </joint>
  <transmission name="hip_a_trans"><joint name="hip_a"/><actuator name="hip_a_motor"/>
    <mechanicalReduction>2</mechanicalReduction></transmission>
  <transmission name="knee_trans"><joint name="knee"/><actuator name="knee_motor"/>
    <mechanicalReduction>2</mechanicalReduction></transmission>
</robot>
)";

RobotSources primitiveSources() {
    return {[](const ImportedMaterial &) -> Result<asset::AssetId, std::string> {
                return Ok(asset::AssetId("tests/material"));
            },
            [](const std::filesystem::path &path) -> Result<ImportedScene, std::string> {
                return Err("the test robots draw no model file, yet " + path.string() + " was imported");
            }};
}

class URDFTest : public AppTestEnvironment {
protected:
    URDFTest() { world_.addDerivation<TransformHierarchy>(); }

    std::unique_ptr<Robot> spawn(const std::filesystem::path &path) {
        auto root = spawnRobot(world_, path);
        EXPECT_TRUE(root) << root.unwrap_err();
        return root ? std::make_unique<Robot>(world_, root.unwrap()) : nullptr;
    }

    Result<RobotAssets, std::string> split(const std::string &urdf, const std::vector<ActuatorGroup> &groups = {}) {
        auto model = UrdfModel::read(root_.write("robot.urdf", urdf));
        if (!model) {
            return Err(std::move(model).unwrap_err());
        }
        return splitRobot(model.unwrap(), asset::AssetId("tests/robot"), {}, groups, primitiveSources());
    }

    TemporaryRoot root_;
    world::World world_;
};

const PrefabAsset::Actuator *actuatorOf(const RobotAssets &robot, const std::string &joint) {
    for (const PrefabAsset::Actuator &actuator : robot.prefab.actuators) {
        if (actuator.joint == joint) {
            return &actuator;
        }
    }
    return nullptr;
}

TEST_F(URDFTest, BuiltinRobotsSpawn) {
    for (const char *file :
         {"acrobot/Acrobot.urdf", "cartpole/cartpole.urdf", "compass_gait_limit_cycle/compass_gait_limit_cycle.urdf",
          "double_pendulum/double_pendulum.urdf", "glider/glider.urdf", "kneed_compass_gait/kneed_compass_gait.urdf",
          "littledog/ground.urdf", "littledog/LittleDog.urdf", "one_d_hopper/one_d_hopper.urdf",
          "undamped_cartpole/undamped_cartpole.urdf", "vibrating_pendulum/vibrating_pendulum.urdf"}) {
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
    const auto robot = spawn(root_.write("spinner.urdf", R"(<?xml version="1.0"?>
<robot name="spinner">
  <link name="body">
    <inertial>
      <origin xyz="0 0 0.5" rpy="0 0 1.5707963267948966"/>
      <mass value="2"/>
      <inertia ixx="1" ixy="0" ixz="0" iyy="2" iyz="0" izz="3"/>
    </inertial>
  </link>
</robot>
)"));
    ASSERT_NE(robot, nullptr);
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

    // Each of its twelve transmissions drives its joint with a torque motor.
    int actuators = 0;
    world_.each<physics::Actuator>([&](world::Entity, const physics::Actuator &actuator) {
        ++actuators;
        EXPECT_EQ(actuator.motor.control, physics::MotorControl::Torque);
        EXPECT_EQ(actuator.gear, 1.0);
    });
    EXPECT_EQ(actuators, 12);
    const auto hip = world_.get<physics::Actuator>(robot->part("front_left_hip_roll").expect("the joint spawns"));
    ASSERT_TRUE(hip);
    EXPECT_EQ(hip->get().name, "front_left_hip_roll");
}

TEST_F(URDFTest, AFixedBaseWeldsARootNoJointAttaches) {
    auto root = spawnRobot(world_, urdf_dir + "littledog/LittleDog.urdf", RobotOptions{JointType::Fixed});
    ASSERT_TRUE(root) << root.unwrap_err();
    EXPECT_EQ(Robot(world_, root.unwrap()).degreeOfFreedom(), 12);
}

TEST_F(URDFTest, AFailedSpawnLeavesNothingInTheWorld) {
    auto root = spawnRobot(world_, root_.write("broken.urdf", R"(<?xml version="1.0"?>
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
)"));
    ASSERT_FALSE(root);
    EXPECT_NE(root.unwrap_err().find("ghost"), std::string::npos) << root.unwrap_err();
    int parts = 0;
    world_.each<world::Name>([&](world::Entity, const world::Name &) { ++parts; });
    EXPECT_EQ(parts, 0);
    auto valid = world_.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();
}

TEST_F(URDFTest, MalformedNumbersAreErrors) {
    auto model = UrdfModel::read(root_.write("bad.urdf", R"(<?xml version="1.0"?>
<robot name="bad">
  <link name="body"><inertial><mass value="1kg"/></inertial></link>
</robot>
)"));
    ASSERT_FALSE(model);
    EXPECT_NE(model.unwrap_err().find("<mass> on line 3"), std::string::npos) << model.unwrap_err();

    // strtod would read "1-2" as two numbers.
    auto glued = UrdfModel::read(root_.write("glued.urdf", R"(<?xml version="1.0"?>
<robot name="glued">
  <link name="body"><inertial><origin xyz="0 1-2"/><mass value="1"/></inertial></link>
</robot>
)"));
    ASSERT_FALSE(glued);
    EXPECT_NE(glued.unwrap_err().find("<origin> on line 3"), std::string::npos) << glued.unwrap_err();
}

TEST_F(URDFTest, TransmissionsGetTorqueMotorsGearedByTheirReduction) {
    auto robot = split(legs_urdf);
    ASSERT_TRUE(robot) << robot.unwrap_err();
    ASSERT_EQ(robot.unwrap().prefab.actuators.size(), 2U);
    EXPECT_EQ(actuatorOf(robot.unwrap(), "hip_b"), nullptr);
    const PrefabAsset::Actuator *knee = actuatorOf(robot.unwrap(), "knee");
    ASSERT_NE(knee, nullptr);
    EXPECT_EQ(knee->name, "knee_motor");
    EXPECT_EQ(knee->gear, 2.0);
    EXPECT_EQ(knee->motor.string(), "tests/robot/motors/knee");
    ASSERT_EQ(robot.unwrap().motors.size(), 2U);
    for (const auto &[id, motor] : robot.unwrap().motors) {
        EXPECT_EQ(motor.control, physics::MotorControl::Torque);
        if (id == knee->motor) {
            // The URDF effort is the joint's, which the gear multiplies the motor's into.
            EXPECT_EQ(motor.effort_limit, 5.0);
        } else {
            EXPECT_TRUE(std::isinf(motor.effort_limit));
        }
    }
}

TEST_F(URDFTest, ActuatorGroupsDriveTheJointsTheyMatch) {
    const asset::AssetId servo("tests/servo");
    auto robot = split(legs_urdf, {ActuatorGroup{"hip_.*", servo, none, Interval{-1.0, 1.0}}});
    ASSERT_TRUE(robot) << robot.unwrap_err();
    ASSERT_EQ(robot.unwrap().prefab.actuators.size(), 3U);
    for (const char *joint : {"hip_a", "hip_b"}) {
        const PrefabAsset::Actuator *hip = actuatorOf(robot.unwrap(), joint);
        ASSERT_NE(hip, nullptr) << joint;
        EXPECT_EQ(hip->motor, servo);
        ASSERT_TRUE(hip->control_range);
        EXPECT_EQ(hip->control_range->upper, 1.0);
    }
    EXPECT_EQ(actuatorOf(robot.unwrap(), "hip_a")->gear, 2.0);
    EXPECT_EQ(actuatorOf(robot.unwrap(), "hip_b")->gear, 1.0);
    EXPECT_EQ(robot.unwrap().motors.size(), 1U);

    auto unmatched = split(legs_urdf, {ActuatorGroup{"elbow", servo, none, none}});
    ASSERT_FALSE(unmatched);
    EXPECT_NE(unmatched.unwrap_err().find("matches no revolute or prismatic joint"), std::string::npos)
        << unmatched.unwrap_err();
    auto twice =
        split(legs_urdf, {ActuatorGroup{"hip_.*", servo, none, none}, ActuatorGroup{".*_b", servo, 3.0, none}});
    ASSERT_FALSE(twice);
    EXPECT_NE(twice.unwrap_err().find("joint hip_b matches actuator groups"), std::string::npos) << twice.unwrap_err();
}

TEST_F(URDFTest, MeshCollisionsAndFixedTransmissionsAreLeftOutWithWarnings) {
    auto robot = split(R"(<?xml version="1.0"?>
<robot name="rock">
  <link name="base"><collision><geometry><mesh filename="rock.obj"/></geometry></collision></link>
  <link name="top"/>
  <joint name="weld" type="fixed"><parent link="base"/><child link="top"/></joint>
  <transmission><joint name="weld"/><actuator name="weld_motor"/></transmission>
</robot>
)");
    ASSERT_TRUE(robot) << robot.unwrap_err();
    EXPECT_TRUE(robot.unwrap().prefab.collisions.empty());
    EXPECT_TRUE(robot.unwrap().prefab.actuators.empty());
    ASSERT_EQ(robot.unwrap().warnings.size(), 2U);
    EXPECT_NE(robot.unwrap().warnings[0].find("is a mesh"), std::string::npos) << robot.unwrap().warnings[0];
    EXPECT_NE(robot.unwrap().warnings[1].find("weld"), std::string::npos) << robot.unwrap().warnings[1];
}

TEST_F(URDFTest, CookedRobotsSpawnAsTheirURDFs) {
    const TemporaryRoot source;
    const TemporaryRoot cooked;
    std::filesystem::copy(urdf_dir + "acrobot", source.path / "acrobot", std::filesystem::copy_options::recursive);
    std::ofstream(source.path / "acrobot/acrobot.robot.json")
        << nlohmann::json{{"schema_version", 1}, {"type", "robot"}, {"id", "tests/acrobot"}, {"source", "Acrobot.urdf"}}
               .dump();
    auto summary = cookAssets({source.path}, cooked.path, {robotCookKind()});
    ASSERT_TRUE(summary) << summary.unwrap_err();
    EXPECT_EQ(summary.unwrap().compiled, 1U);
    auto again = cookAssets({source.path}, cooked.path, {robotCookKind()});
    ASSERT_TRUE(again) << again.unwrap_err();
    EXPECT_EQ(again.unwrap().up_to_date, 1U);

    ASSERT_TRUE(asset::AssetService::mount(cooked.path));
    auto prefab = asset::AssetService::load<PrefabAsset>(asset::AssetId("tests/acrobot"));
    ASSERT_TRUE(prefab) << prefab.unwrap_err();
    auto spawned = physics::spawnSimulated(world_, *prefab.unwrap());
    ASSERT_TRUE(spawned) << spawned.unwrap_err();
    const Robot robot(world_, spawned.unwrap().nodes.front());
    EXPECT_EQ(robot.degreeOfFreedom(), 2);
    EXPECT_TRUE(robot.part("upper_link_collision"));
    const auto elbow = world_.get<physics::Actuator>(robot.part("elbow").expect("the joint spawns"));
    ASSERT_TRUE(elbow);
    EXPECT_EQ(elbow->get().motor.control, physics::MotorControl::Torque);
}

} // namespace

#include "asset/asset_service.h"
#include "env.h"
#include "model/asset_cook.h"
#include "model/import/importer.h"
#include "model/model.h"
#include "model/model_asset_providers.h"
#include "model/prefab_physics.h"
#include "physics/articulation.h"
#include "physics/physics_components.h"
#include "render/material/asset/material_provider.h"
#include "robotics/robot.h"
#include "robotics/robot_assets.h"
#include "testing/common.h"
#include "world/name.h"
#include "world/transform_hierarchy.h"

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

/// Imports the model files a robot's mesh collisions name.
RobotSources modelSources() {
    return {[](const ImportedMaterial &) -> Result<asset::AssetId, std::string> {
                return Ok(asset::AssetId("tests/material"));
            },
            [](const std::filesystem::path &path) { return importFile(path); }};
}

template <typename Provider, typename T>
Result<Unit, std::string> insertSplitAssets(const std::vector<std::pair<asset::AssetId, T>> &assets) {
    auto provider = asset::AssetService::provider<Provider>();
    if (!provider) {
        return Err(std::move(provider).unwrap_err());
    }
    for (const auto &[id, item] : assets) {
        if (auto inserted = provider.unwrap().get().insert(id, item); !inserted) {
            return Err(std::move(inserted).unwrap_err());
        }
    }
    return Ok(unit);
}

/// Compiles `path` through the offline URDF compiler (`UrdfModel::read` + `splitRobot`), inserts the resulting assets
/// into the providers under a unique test id, and spawns the prefab simulated into `world`.
Result<world::Entity, std::string> spawnCompiledUrdf(world::World &world, const std::filesystem::path &path,
                                                     const RobotOptions &options = {}) {
    static std::atomic<u64> counter{0};
    const asset::AssetId id("tests/urdf_split_" + std::to_string(counter++));
    auto model = UrdfModel::read(path);
    if (!model) {
        return Err(std::move(model).unwrap_err());
    }
    auto instances = asset::AssetService::provider<render::material::MaterialInstanceProvider>();
    if (!instances) {
        return Err(std::move(instances).unwrap_err());
    }
    const RobotSources sources{[&](const ImportedMaterial &material) -> Result<asset::AssetId, std::string> {
                                   auto built = buildMaterial(material);
                                   if (!built) {
                                       return Err(std::move(built).unwrap_err());
                                   }
                                   auto inserted = instances.unwrap().get().insert(std::move(built).unwrap());
                                   if (!inserted) {
                                       return Err(std::move(inserted).unwrap_err());
                                   }
                                   return Ok(inserted.unwrap().id());
                               },
                               [](const std::filesystem::path &file) { return importFile(file); }};
    auto split = splitRobot(model.unwrap(), id, options, {}, sources);
    if (!split) {
        return Err(std::move(split).unwrap_err());
    }
    const RobotAssets &robot = split.unwrap();
    for (auto inserted :
         {insertSplitAssets<MeshAssetProvider>(buildMeshes(robot.meshes).expect("the robot's meshes build")),
          insertSplitAssets<SkeletonAssetProvider>(robot.skeletons),
          insertSplitAssets<AnimationAssetProvider>(robot.animations),
          insertSplitAssets<physics::ColliderProvider>(robot.colliders),
          insertSplitAssets<physics::BodyProvider>(robot.bodies),
          insertSplitAssets<physics::PhysicsMaterialProvider>(robot.physics_materials),
          insertSplitAssets<physics::MotorProvider>(robot.motors)}) {
        if (!inserted) {
            return Err(std::move(inserted).unwrap_err());
        }
    }
    auto prefabs = asset::AssetService::provider<PrefabAssetProvider>();
    if (!prefabs) {
        return Err(std::move(prefabs).unwrap_err());
    }
    auto prefab = prefabs.unwrap().get().insert(id, robot.prefab);
    if (!prefab) {
        return Err(std::move(prefab).unwrap_err());
    }
    auto spawned = physics::spawnSimulated(world, *prefab.unwrap());
    if (!spawned) {
        return Err(std::move(spawned).unwrap_err());
    }
    return Ok(spawned.unwrap().nodes.front());
}

class URDFTest : public AppTestEnvironment {
protected:
    URDFTest() { world_.addDerivation<TransformHierarchy>(); }

    std::unique_ptr<Robot> spawn(const std::filesystem::path &path) {
        auto root = spawnCompiledUrdf(world_, path);
        EXPECT_TRUE(root) << root.unwrap_err();
        return root ? std::make_unique<Robot>(world_, root.unwrap()) : nullptr;
    }

    std::unique_ptr<Robot> spawnCooked(const std::string &asset_id) {
        auto prefab = asset::AssetService::load<PrefabAsset>(asset::AssetId(asset_id));
        EXPECT_TRUE(prefab) << asset_id << ": " << prefab.unwrap_err();
        if (!prefab) {
            return nullptr;
        }
        auto spawned = physics::spawnSimulated(world_, *prefab.unwrap());
        EXPECT_TRUE(spawned) << asset_id << ": " << spawned.unwrap_err();
        return spawned ? std::make_unique<Robot>(world_, spawned.unwrap().nodes.front()) : nullptr;
    }

    Result<RobotAssets, std::string> split(const std::string &urdf, const std::vector<ActuatorGroup> &groups = {},
                                           const RobotSources &sources = primitiveSources()) {
        return splitFile(root_.write("robot.urdf", urdf), groups, sources);
    }

    static Result<RobotAssets, std::string> splitFile(const std::filesystem::path &path,
                                                      const std::vector<ActuatorGroup> &groups,
                                                      const RobotSources &sources) {
        auto model = UrdfModel::read(path);
        if (!model) {
            return Err(std::move(model).unwrap_err());
        }
        return splitRobot(model.unwrap(), asset::AssetId("tests/robot"), {}, groups, sources);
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
    for (const char *asset_id :
         {"robots/acrobot", "robots/cartpole", "robots/compass_gait_limit_cycle", "robots/double_pendulum",
          "robots/glider", "robots/kneed_compass_gait", "robots/littledog", "robots/one_d_hopper",
          "robots/undamped_cartpole", "robots/vibrating_pendulum"}) {
        SCOPED_TRACE(asset_id);
        EXPECT_NE(spawnCooked(asset_id), nullptr);
    }
    // Welded to the world throughout, the ground spawns as static shapes with no articulation.
    auto ground_prefab = asset::AssetService::load<PrefabAsset>(asset::AssetId("robots/littledog_ground"));
    ASSERT_TRUE(ground_prefab) << ground_prefab.unwrap_err();
    auto ground = physics::spawnSimulated(world_, *ground_prefab.unwrap());
    ASSERT_TRUE(ground) << ground.unwrap_err();
    EXPECT_FALSE(world_.has<physics::Articulation>(ground.unwrap().nodes.front()));
}

TEST_F(URDFTest, TheGlidersThinCurvedMeshesAllBecomeValidHulls) {
    // Its fins are plates a few millimetres thick under finely sampled outlines, whose hulls have sliver faces.
    auto robot = splitFile(urdf_dir + "glider/glider.urdf", {}, modelSources());
    ASSERT_TRUE(robot) << robot.unwrap_err();
    for (const std::string &warning : robot.unwrap().warnings) {
        EXPECT_EQ(warning.find("convex hull"), std::string::npos) << warning;
    }
    ASSERT_EQ(robot.unwrap().colliders.size(), 8U);
    for (const auto &[id, collider] : robot.unwrap().colliders) {
        const auto *hull = std::get_if<geometry::ConvexHullf>(&collider.shapes[0].shape);
        ASSERT_NE(hull, nullptr) << id.string();
        auto valid = hull->validate();
        EXPECT_TRUE(valid) << id.string() << ": " << valid.unwrap_err();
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
    const auto *cylinder = std::get_if<geometry::Cylinderf>(&shape->get().shape);
    ASSERT_NE(cylinder, nullptr);
    EXPECT_FLOAT_EQ(cylinder->radius(), 0.05F);
    EXPECT_FLOAT_EQ(cylinder->length(), 1.1F);

    const LinkPose pose = robot->worldPose(*collider).expect("the collider is posed");
    EXPECT_TRUE(pose.translation().isApprox(Eigen::Vector3d(0.0, 0.15, -0.5), 1e-6));
    const Eigen::Vector3d axis = pose.linear() * Eigen::Vector3d::UnitZ();
    EXPECT_TRUE(axis.isApprox(Eigen::Vector3d::UnitZ(), 1e-6)) << axis.transpose();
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
    // Its body box, and a capsule and a foot sphere on each lower leg.
    EXPECT_EQ(colliders, 9);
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
    auto root = spawnCompiledUrdf(world_, urdf_dir + "littledog/LittleDog.urdf", RobotOptions{JointType::Fixed});
    ASSERT_TRUE(root) << root.unwrap_err();
    EXPECT_EQ(Robot(world_, root.unwrap()).degreeOfFreedom(), 12);
}

TEST_F(URDFTest, AMimicIsANearRigidJointCoupling) {
    std::string urdf = legs_urdf;
    const std::string hip_b = R"(<joint name="hip_b" type="continuous"><parent link="world"/><child link="b"/>)";
    urdf.replace(urdf.find(hip_b), hip_b.size(), hip_b + R"(<mimic joint="hip_a" multiplier="-0.5" offset="0.1"/>)");
    auto robot = split(urdf);
    ASSERT_TRUE(robot) << robot.unwrap_err();
    const physics::ArticulationConstraints &constraints = robot.unwrap().skeletons.at(0).second.constraints;
    ASSERT_EQ(constraints.couplings.size(), 1U);
    const physics::Coupling &mimic = constraints.couplings[0];
    EXPECT_EQ(mimic.kind, physics::Coupling::Kind::Joint);
    EXPECT_EQ(mimic.first, "hip_b");
    ASSERT_TRUE(mimic.second);
    EXPECT_EQ(*mimic.second, "hip_a");
    EXPECT_EQ(mimic.polynomial, (std::array<f64, 5>{0.1, -0.5, 0.0, 0.0, 0.0}));
    EXPECT_FALSE(mimic.softness);

    urdf.replace(urdf.find("joint=\"hip_a\" multiplier"), 13, "joint=\"nowhere\"");
    EXPECT_TRUE(split(urdf).is_err()) << "a mimic of no joint";
}

TEST_F(URDFTest, AFailedSpawnLeavesNothingInTheWorld) {
    auto root = spawnCompiledUrdf(world_, root_.write("broken.urdf", R"(<?xml version="1.0"?>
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
    auto robot = split(legs_urdf, {ActuatorGroup{"hip_.*", servo, none, physics::Interval{-1.0, 1.0}}});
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

TEST_F(URDFTest, MeshCollisionsBecomeConvexPiecesAndFlatOnesAreThickened) {
    root_.write("rock.obj", "v -0.5 -0.5 -0.5\nv 0.5 -0.5 -0.5\nv 0.5 0.5 -0.5\nv -0.5 0.5 -0.5\n"
                            "v -0.5 -0.5 0.5\nv 0.5 -0.5 0.5\nv 0.5 0.5 0.5\nv -0.5 0.5 0.5\nv 0 0 0\n"
                            "f 1 4 3 2\nf 5 6 7 8\nf 1 2 6 5\nf 2 3 7 6\nf 3 4 8 7\nf 4 1 5 8\n");
    root_.write("sheet.obj", "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n");
    // an L-shaped prism, filling 3 of its hull's 3.5
    root_.write("ell.obj", "v 0 0 0\nv 2 0 0\nv 2 1 0\nv 1 1 0\nv 1 2 0\nv 0 2 0\n"
                           "v 0 0 1\nv 2 0 1\nv 2 1 1\nv 1 1 1\nv 1 2 1\nv 0 2 1\n"
                           "f 1 6 5 4 3 2\nf 7 8 9 10 11 12\nf 1 2 8 7\nf 2 3 9 8\nf 3 4 10 9\nf 4 5 11 10\n"
                           "f 5 6 12 11\nf 6 1 7 12\n");
    auto robot = split(R"(<?xml version="1.0"?>
<robot name="rock">
  <link name="base">
    <collision name="rock"><geometry><mesh filename="rock.obj" scale="1 2 3"/></geometry></collision>
    <collision name="sheet"><geometry><mesh filename="sheet.obj"/></geometry></collision>
    <collision name="ell"><geometry><mesh filename="ell.obj"/></geometry></collision>
  </link>
  <link name="top"/>
  <joint name="weld" type="fixed"><parent link="base"/><child link="top"/></joint>
  <transmission><joint name="weld"/><actuator name="weld_motor"/></transmission>
</robot>
)",
                       {}, modelSources());
    ASSERT_TRUE(robot) << robot.unwrap_err();
    const auto &colliders = robot.unwrap().colliders;
    ASSERT_EQ(colliders.size(), 3U);
    const auto hulls = [&](usize collider) {
        std::vector<const geometry::ConvexHullf *> found;
        for (const physics::ColliderAsset::Shape &shape : colliders[collider].second.shapes) {
            found.push_back(std::get_if<geometry::ConvexHullf>(&shape.shape));
            EXPECT_NE(found.back(), nullptr);
        }
        return found;
    };

    const auto rock = hulls(0);
    ASSERT_EQ(rock.size(), 1U);
    ASSERT_NE(rock[0], nullptr);
    EXPECT_TRUE(rock[0]->validate());
    // the point inside the cube is no hull point
    EXPECT_EQ(rock[0]->positions().size(), 8U);
    EXPECT_TRUE(rock[0]->aabb().maxVertex().isApprox(Eigen::Vector3f(0.5F, 1.0F, 1.5F)));

    const auto sheet = hulls(1);
    ASSERT_EQ(sheet.size(), 1U);
    ASSERT_NE(sheet[0], nullptr);
    EXPECT_TRUE(sheet[0]->validate());
    // 1% of the square's largest principal extent, between its side and its diagonal
    const Eigen::Vector3f sheet_size = sheet[0]->aabb().sizes();
    EXPECT_GE(sheet_size.z(), 0.01F - 1e-5F);
    EXPECT_LE(sheet_size.z(), 0.0142F);
    EXPECT_NEAR(sheet_size.x(), 1.0F, 1e-4F);

    const auto ell = hulls(2);
    ASSERT_GE(ell.size(), 2U);
    const auto covered = [&](const Eigen::Vector3f &point) {
        return std::any_of(ell.begin(), ell.end(), [&](const geometry::ConvexHullf *piece) {
            return piece != nullptr && piece->contain(point, 0.0F);
        });
    };
    for (const geometry::ConvexHullf *piece : ell) {
        ASSERT_NE(piece, nullptr);
        EXPECT_TRUE(piece->validate());
    }
    EXPECT_TRUE(covered(Eigen::Vector3f(0.5F, 0.5F, 0.5F)));
    EXPECT_TRUE(covered(Eigen::Vector3f(1.5F, 0.5F, 0.5F)));
    EXPECT_TRUE(covered(Eigen::Vector3f(0.5F, 1.5F, 0.5F)));
    EXPECT_FALSE(covered(Eigen::Vector3f(1.5F, 1.5F, 0.5F))) << "the notch is filled";

    EXPECT_TRUE(robot.unwrap().prefab.actuators.empty());
    ASSERT_EQ(robot.unwrap().warnings.size(), 2U);
    EXPECT_NE(robot.unwrap().warnings[0].find("sheet"), std::string::npos) << robot.unwrap().warnings[0];
    EXPECT_NE(robot.unwrap().warnings[0].find("thickened"), std::string::npos) << robot.unwrap().warnings[0];
    EXPECT_NE(robot.unwrap().warnings[1].find("weld"), std::string::npos) << robot.unwrap().warnings[1];
}

TEST_F(URDFTest, LinksWithoutCollisionsCollideWithTheirVisualsOnlyWhenAsked) {
    const std::string urdf = R"(<?xml version="1.0"?>
<robot name="shown">
  <link name="body">
    <visual><origin xyz="0 0 1"/><geometry><box size="1 2 3"/></geometry></visual>
    <visual><geometry><sphere radius="0.5"/></geometry></visual>
  </link>
  <link name="foot">
    <visual><geometry><box size="1 1 1"/></geometry></visual>
    <collision name="sole"><geometry><sphere radius="0.1"/></geometry></collision>
  </link>
  <joint name="ankle" type="fixed"><parent link="body"/><child link="foot"/></joint>
</robot>
)";
    auto strict = split(urdf);
    ASSERT_TRUE(strict) << strict.unwrap_err();
    ASSERT_EQ(strict.unwrap().prefab.collisions.size(), 1U);
    EXPECT_EQ(strict.unwrap().prefab.collisions[0].name, "sole");

    auto model = UrdfModel::read(root_.write("shown.urdf", urdf));
    ASSERT_TRUE(model) << model.unwrap_err();
    RobotOptions options;
    options.collision_from_visuals = true;
    auto shown = splitRobot(model.unwrap(), asset::AssetId("tests/robot"), options, {}, primitiveSources());
    ASSERT_TRUE(shown) << shown.unwrap_err();
    const auto &collisions = shown.unwrap().prefab.collisions;
    ASSERT_EQ(collisions.size(), 3U);
    EXPECT_EQ(collisions[0].name, "body_visual_collision_0");
    EXPECT_EQ(collisions[1].name, "body_visual_collision_1");
    // the foot has a collision of its own, so its visual stays only a visual
    EXPECT_EQ(collisions[2].name, "sole");
    const physics::ColliderAsset &box = shown.unwrap().colliders[0].second;
    ASSERT_NE(std::get_if<geometry::Box3f>(&box.shapes[0].shape), nullptr);
    EXPECT_TRUE(box.shapes[0].pose.translation().isApprox(Eigen::Vector3d(0.0, 0.0, 1.0)));
}

TEST_F(URDFTest, TheManifestAsksForCollisionsFromVisuals) {
    root_.write("robot.urdf", legs_urdf);
    const auto manifest = [&](const nlohmann::json &from_visuals) {
        nlohmann::json json{{"schema_version", 1}, {"type", "robot"}, {"id", "tests/legs"}, {"source", "robot.urdf"}};
        if (!from_visuals.is_null()) {
            json["collision_from_visuals"] = from_visuals;
        }
        return RobotManifest::parse(root_.write("legs.robot.json", json.dump()));
    };
    auto plain = manifest(nullptr);
    ASSERT_TRUE(plain) << plain.unwrap_err();
    EXPECT_FALSE(plain.unwrap().options.collision_from_visuals);
    auto asked = manifest(true);
    ASSERT_TRUE(asked) << asked.unwrap_err();
    EXPECT_TRUE(asked.unwrap().options.collision_from_visuals);
    auto wrong = manifest("yes");
    ASSERT_FALSE(wrong);
    EXPECT_NE(wrong.unwrap_err().find("collision_from_visuals must be a boolean"), std::string::npos)
        << wrong.unwrap_err();
}

TEST_F(URDFTest, ImportedRobotsCookAndSpawnAsTheirURDFs) {
    const TemporaryRoot source;
    const TemporaryRoot cooked;
    auto description = readRobot(urdf_dir + "acrobot/Acrobot.urdf");
    ASSERT_TRUE(description) << description.unwrap_err();
    auto imported = importRobot(
        description.unwrap(), asset::AssetId("tests/acrobot"), source.path / "acrobot", {}, {},
        [](const std::filesystem::path &file) { return importFile(file); },
        ImportProvenance{"Acrobot.urdf", 0, "urdf", {}}, false);
    ASSERT_TRUE(imported) << imported.unwrap_err();
    auto summary = cookAssets({source.path}, cooked.path, assetCookKinds());
    ASSERT_TRUE(summary) << summary.unwrap_err();
    EXPECT_GT(summary.unwrap().compiled, 1U);
    auto again = cookAssets({source.path}, cooked.path, assetCookKinds());
    ASSERT_TRUE(again) << again.unwrap_err();
    EXPECT_EQ(again.unwrap().compiled, 0U);

    // Motors and physics materials are documents the runtime reads from their authored root.
    ASSERT_TRUE(asset::AssetService::mount(cooked.path));
    ASSERT_TRUE(asset::AssetService::mount(source.path));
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

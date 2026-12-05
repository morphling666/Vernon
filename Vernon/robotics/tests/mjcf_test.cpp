#include "asset/asset_service.h"
#include "env.h"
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
#include "world/transform_hierarchy.h"

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>

using namespace vernon;
using namespace vernon::robotics;

namespace {

const std::filesystem::path go2_dir = vernon_base_dir + "assets/builtin/robotics/mjcf/unitree_go2/";

class TemporaryRoot {
public:
    TemporaryRoot() {
        static std::atomic<u64> counter{0};
        const auto suffix = std::chrono::steady_clock::now().time_since_epoch().count();
        path = std::filesystem::temp_directory_path() /
               ("vernon_mjcf_" + std::to_string(suffix) + "_" + std::to_string(counter++));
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

RobotSources primitiveSources() {
    return {[](const ImportedMaterial &) -> Result<asset::AssetId, std::string> {
                return Ok(asset::AssetId("tests/material"));
            },
            [](const std::filesystem::path &path) -> Result<ImportedScene, std::string> {
                return Err("the test robots draw no model file, yet " + path.string() + " was imported");
            }};
}

const MjcfModel::Geom *geomNamed(const MjcfModel &model, const std::string &name) {
    for (const MjcfModel::Body &body : model.bodies) {
        for (const MjcfModel::Geom &geom : body.geoms) {
            if (geom.name == name) {
                return &geom;
            }
        }
    }
    return nullptr;
}

const MjcfModel::Joint *jointNamed(const MjcfModel &model, const std::string &name) {
    for (const MjcfModel::Body &body : model.bodies) {
        for (const MjcfModel::Joint &joint : body.joints) {
            if (joint.name == name) {
                return &joint;
            }
        }
    }
    return nullptr;
}

const MjcfModel::Actuator *actuatorNamed(const MjcfModel &model, const std::string &name) {
    for (const MjcfModel::Actuator &actuator : model.actuators) {
        if (actuator.name == name) {
            return &actuator;
        }
    }
    return nullptr;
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

/// Compiles `path` through the offline MJCF compiler (`MjcfModel::read` + `splitRobot`), inserts the resulting assets
/// into the providers under a unique test id, and spawns the prefab simulated into `world`.
Result<world::Entity, std::string> spawnCompiledMjcf(world::World &world, const std::filesystem::path &path) {
    static std::atomic<u64> counter{0};
    const asset::AssetId id("tests/mjcf_split_" + std::to_string(counter++));
    auto model = MjcfModel::read(path);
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
    auto split = splitRobot(model.unwrap(), id, {}, {}, sources);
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

class MJCFTest : public AppTestEnvironment {
protected:
    MJCFTest() { world_.addDerivation<TransformHierarchy>(); }

    Result<MjcfModel, std::string> read(const std::string &body, const std::string &rest = "",
                                        const std::string &defaults = "") {
        return MjcfModel::read(root_.write("robot.xml", "<mujoco model=\"robot\">" + defaults + "<worldbody>" + body +
                                                            "</worldbody>" + rest + "</mujoco>"));
    }

    Result<RobotAssets, std::string> split(const MjcfModel &model, const std::vector<ActuatorGroup> &groups = {}) {
        return splitRobot(model, asset::AssetId("tests/robot"), {}, groups, primitiveSources());
    }

    std::unique_ptr<Robot> spawn(const std::filesystem::path &path) {
        auto root = spawnCompiledMjcf(world_, path);
        EXPECT_TRUE(root) << root.unwrap_err();
        return root ? std::make_unique<Robot>(world_, root.unwrap()) : nullptr;
    }

    TemporaryRoot root_;
    world::World world_;
};

TEST_F(MJCFTest, Go2CompilesAsMuJoCoDoes) {
    auto read = MjcfModel::read(go2_dir / "go2.xml");
    ASSERT_TRUE(read) << read.unwrap_err();
    const MjcfModel &go2 = read.unwrap();
    EXPECT_EQ(go2.name, "go2");
    // The world, the base and three bodies per leg.
    ASSERT_EQ(go2.bodies.size(), 14U);
    EXPECT_EQ(go2.meshes.size(), 16U);
    ASSERT_EQ(go2.actuators.size(), 12U);

    const MjcfModel::Body *base = go2.body("base");
    ASSERT_NE(base, nullptr);
    ASSERT_EQ(base->joints.size(), 1U);
    EXPECT_EQ(base->joints[0].type, MjcfModel::JointType::Free);
    ASSERT_TRUE(base->inertial);
    EXPECT_DOUBLE_EQ(base->inertial->mass, 6.921);
    EXPECT_TRUE(base->pose.position.isApprox(Eigen::Vector3d(0.0, 0.0, 0.445)));

    // The abduction class overrides go2's axis and adds a range; damping, armature and frictionloss come from go2.
    const MjcfModel::Joint *hip = jointNamed(go2, "FL_hip_joint");
    ASSERT_NE(hip, nullptr);
    EXPECT_TRUE(hip->axis.isApprox(Eigen::Vector3d::UnitX()));
    ASSERT_TRUE(hip->range);
    EXPECT_DOUBLE_EQ(hip->range->lower, -1.0472);
    EXPECT_DOUBLE_EQ(hip->damping, 2.0);
    EXPECT_DOUBLE_EQ(hip->armature, 0.01);
    EXPECT_DOUBLE_EQ(hip->frictionloss, 0.2);
    const MjcfModel::Joint *knee = jointNamed(go2, "RR_calf_joint");
    ASSERT_NE(knee, nullptr);
    EXPECT_TRUE(knee->axis.isApprox(Eigen::Vector3d::UnitY()));
    EXPECT_DOUBLE_EQ(knee->range->upper, -0.83776);

    // The foot class sits under collision under go2: its own friction, condim and priority over go2's.
    const MjcfModel::Geom *foot = geomNamed(go2, "FL");
    ASSERT_NE(foot, nullptr);
    ASSERT_TRUE(std::holds_alternative<MjcfModel::Sphere>(foot->shape));
    EXPECT_DOUBLE_EQ(std::get<MjcfModel::Sphere>(foot->shape).radius, 0.022);
    EXPECT_TRUE(foot->pose.position.isApprox(Eigen::Vector3d(-0.002, 0.0, -0.213)));
    EXPECT_EQ(foot->group, 3);
    EXPECT_EQ(foot->condim, 6);
    EXPECT_EQ(foot->priority, 1);
    EXPECT_TRUE(foot->friction.isApprox(Eigen::Vector3d(0.8, 0.02, 0.01)));

    const MjcfModel::Body *base_body = go2.body("base");
    const MjcfModel::Geom &visual = base_body->geoms.front();
    EXPECT_EQ(visual.contype, 0U);
    EXPECT_EQ(visual.group, 2);
    EXPECT_TRUE(visual.rgba.isApprox(Eigen::Vector4d(0.0, 0.0, 0.0, 1.0)));

    const MjcfModel::Actuator *calf = actuatorNamed(go2, "FL_calf");
    ASSERT_NE(calf, nullptr);
    EXPECT_EQ(calf->joint, "FL_calf_joint");
    EXPECT_DOUBLE_EQ(calf->gain, 1.0);
    EXPECT_TRUE(calf->bias.isZero());
    ASSERT_TRUE(calf->control_range);
    EXPECT_DOUBLE_EQ(calf->control_range->upper, 45.43);
    EXPECT_DOUBLE_EQ(actuatorNamed(go2, "FL_hip")->control_range->upper, 23.7);
}

TEST_F(MJCFTest, Go2SpawnsWithItsFeetWhereMuJoCoPutsThem) {
    const auto robot = spawn(go2_dir / "go2.xml");
    ASSERT_NE(robot, nullptr);
    EXPECT_EQ(robot->degreeOfFreedom(), 6 + 12);
    EXPECT_NEAR(robot->mass(), 6.921 + 4 * (0.678 + 1.152 + 0.241352), 1e-9);
    EXPECT_TRUE(world_.has<physics::SelfCollision>(robot->root()));

    // Each leg's hip, thigh, two calf cylinders and foot, and the base's box, cylinder and sphere.
    int colliders = 0;
    world_.each<physics::Collider>([&](world::Entity entity, const physics::Collider &collider) {
        ++colliders;
        EXPECT_TRUE(robot->boneOf(entity)) << "every geom moves with a link";
        EXPECT_EQ(collider.filter.groups, 1U | (1U << 16U));
        EXPECT_EQ(collider.filter.mask, 1U | (1U << 16U));
    });
    EXPECT_EQ(colliders, 3 + 4 * 5);

    const world::Entity foot = robot->part("FL").expect("the foot geom spawns");
    const auto collider = world_.get<physics::Collider>(foot);
    ASSERT_TRUE(collider);
    const physics::ContactMaterial &material = collider->get().material;
    EXPECT_DOUBLE_EQ(material.static_friction, 0.8);
    EXPECT_DOUBLE_EQ(material.torsional_friction, 0.02);
    EXPECT_DOUBLE_EQ(material.rolling_friction, 0.01);
    EXPECT_EQ(material.priority, 1);
    EXPECT_EQ(material.friction_combine, physics::ContactMaterial::Max);
    // The free base is where its q puts it, at the origin, as MuJoCo's qpos; then the hip, thigh and calf offsets,
    // and the foot's own.
    const Eigen::Vector3d foot_at(0.1934 - 0.002, 0.0465 + 0.0955, -0.213 - 0.213);
    EXPECT_TRUE(robot->worldPose(foot).expect("the foot is posed").translation().isApprox(foot_at, 1e-6));
    Eigen::VectorXd q = Eigen::VectorXd::Zero(robot->configLength());
    q(0) = 1.0;
    q(6) = 0.445;
    robot->setStateVector(q, Eigen::VectorXd::Zero(robot->degreeOfFreedom()));
    EXPECT_TRUE(robot->worldPose(foot)
                    .expect("the foot is posed")
                    .translation()
                    .isApprox(foot_at + Eigen::Vector3d(0.0, 0.0, 0.445), 1e-6));
    // condim 1 is frictionless.
    const auto box = world_.get<physics::Collider>(robot->part("base_geom5").expect("the base box spawns"));
    ASSERT_TRUE(box);
    EXPECT_EQ(box->get().material.static_friction, 0.0);
    EXPECT_TRUE(robot->part("imu"));

    // The document's motors: torques through gear 1, limited by their control ranges.
    int actuators = 0;
    world_.each<physics::Actuator>([&](world::Entity, const physics::Actuator &actuator) {
        ++actuators;
        EXPECT_EQ(actuator.motor.control, physics::MotorControl::Torque);
        EXPECT_EQ(actuator.gear, 1.0);
        EXPECT_FALSE(actuator.control_range);
    });
    EXPECT_EQ(actuators, 12);
    const auto knee = world_.get<physics::Actuator>(robot->part("FL_calf_joint").expect("the joint spawns"));
    ASSERT_TRUE(knee);
    EXPECT_EQ(knee->get().name, "FL_calf");
    EXPECT_DOUBLE_EQ(knee->get().motor.effort_limit, 45.43);
}

TEST_F(MJCFTest, AuthoredSoftnessIsTheMaterialsSoftConstraintAndTheRestStaysNearRigid) {
    const auto path = root_.write("soft.xml", R"(<mujoco model="soft"><worldbody>
        <body name="a"><freejoint/>
          <geom name="timed" group="3" type="sphere" size="0.1" solref="0.02 1" solimp="0.9 0.9 0.001"/>
          <geom name="direct" group="3" type="sphere" size="0.1" pos="0.3 0 0" solref="-1000 -20"
                solimp="0.9 0.9 0.001"/>
          <geom name="plain" group="3" type="sphere" size="0.1" pos="0.6 0 0"/>
        </body></worldbody></mujoco>)");
    const auto robot = spawn(path);
    ASSERT_NE(robot, nullptr);
    const auto material = [&](const std::string &name) {
        const auto part = robot->part(name);
        EXPECT_TRUE(part) << name;
        const auto collider = part ? world_.get<physics::Collider>(*part) : none;
        EXPECT_TRUE(collider) << name;
        return collider ? collider->get().material : physics::ContactMaterial{};
    };
    using Solref = std::array<f64, 2>;
    using Solimp = std::array<f64, 5>;
    const auto timed = material("timed").soft_constraint;
    ASSERT_TRUE(timed);
    EXPECT_EQ(timed->solref, (Solref{0.02, 1.0}));
    // A partial solimp keeps MuJoCo's defaults past what it gives.
    EXPECT_EQ(timed->solimp, (Solimp{0.9, 0.9, 0.001, 0.5, 2.0}));
    EXPECT_EQ(timed->impratio, 1.0);
    const auto direct = material("direct").soft_constraint;
    ASSERT_TRUE(direct);
    EXPECT_EQ(direct->solref, (Solref{-1000.0, -20.0}));
    EXPECT_FALSE(material("plain").soft_constraint);

    // Go2's feet take their class's softness; its base, which sets none, stays near-rigid.
    const auto go2 = spawn(go2_dir / "go2.xml");
    ASSERT_NE(go2, nullptr);
    const auto foot = world_.get<physics::Collider>(go2->part("FL").expect("the foot spawns"))->get().material;
    ASSERT_TRUE(foot.soft_constraint);
    EXPECT_EQ(foot.soft_constraint->solref, (Solref{0.02, 1.0}));
    EXPECT_EQ(foot.soft_constraint->solimp, (Solimp{0.015, 1.0, 0.022, 0.5, 2.0}));
    // Its `<option impratio="100">` cuts the feet's sliding friction regularization.
    EXPECT_EQ(foot.soft_constraint->impratio, 100.0);
    const auto base = world_.get<physics::Collider>(go2->part("base_geom5").expect("the base box spawns"));
    EXPECT_FALSE(base->get().material.soft_constraint);

    const auto rejected = read(R"(<body><freejoint/><geom type="sphere" size="0.1" solref="0.02 -1"/></body>)");
    ASSERT_FALSE(rejected);
    EXPECT_NE(rejected.unwrap_err().find("solref"), std::string::npos);
    const auto refused = read("", "", R"(<option impratio="0"/>)");
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.unwrap_err().find("impratio"), std::string::npos);
}

TEST_F(MJCFTest, DefaultsApplyByClassThenChildclassWithPartialOverrides) {
    auto model = read(R"(
<body name="a" childclass="soft">
  <joint name="j"/>
  <geom name="plain" type="sphere" size="0.1"/>
  <geom name="hard" class="hard" type="sphere" size="0.1" friction="0.3"/>
  <body name="b">
    <joint name="k" class="hard"/>
    <geom name="inner" type="box" size="0.1 0.2"/>
  </body>
</body>)",
                      "", R"(
<default>
  <geom friction="0.9 0.1 0.2" size="0.5 0.5 0.5"/>
  <default class="soft">
    <joint damping="3" axis="1 0 0"/>
    <geom condim="4"/>
    <default class="hard"><joint damping="7"/><geom friction="0.4"/></default>
  </default>
</default>)");
    ASSERT_TRUE(model) << model.unwrap_err();
    EXPECT_DOUBLE_EQ(jointNamed(model.unwrap(), "j")->damping, 3.0);
    EXPECT_TRUE(jointNamed(model.unwrap(), "j")->axis.isApprox(Eigen::Vector3d::UnitX()));
    // A nested class inherits what it does not set.
    EXPECT_DOUBLE_EQ(jointNamed(model.unwrap(), "k")->damping, 7.0);
    EXPECT_TRUE(jointNamed(model.unwrap(), "k")->axis.isApprox(Eigen::Vector3d::UnitX()));
    // A partial friction list sets its leading entries only.
    EXPECT_TRUE(geomNamed(model.unwrap(), "plain")->friction.isApprox(Eigen::Vector3d(0.9, 0.1, 0.2)));
    EXPECT_EQ(geomNamed(model.unwrap(), "plain")->condim, 4);
    EXPECT_TRUE(geomNamed(model.unwrap(), "hard")->friction.isApprox(Eigen::Vector3d(0.3, 0.1, 0.2)));
    // The childclass reaches the nested body; a partial size keeps the default's third entry.
    const MjcfModel::Geom *inner = geomNamed(model.unwrap(), "inner");
    EXPECT_EQ(inner->condim, 4);
    EXPECT_TRUE(std::get<MjcfModel::Box>(inner->shape).half_extents.isApprox(Eigen::Vector3d(0.1, 0.2, 0.5)));
}

TEST_F(MJCFTest, OrientationsComposeAsMuJoCos) {
    auto model = read(R"(
<body name="intrinsic" euler="90 90 0"><geom type="sphere" size="1"/></body>
<body name="turned" axisangle="0 0 1 90"><geom type="sphere" size="1"/></body>
<body name="aimed" zaxis="1 0 0"><geom type="sphere" size="1"/></body>
<body name="framed" xyaxes="0 1 0 -1 0 0"><geom type="sphere" size="1"/></body>)");
    ASSERT_TRUE(model) << model.unwrap_err();
    const auto rotation = [&](const std::string &name) {
        return model.unwrap().body(name)->pose.rotation.toRotationMatrix();
    };
    const auto about = [](f64 degrees, const Eigen::Vector3d &axis) {
        return Eigen::AngleAxisd(degrees * EIGEN_PI / 180.0, axis).toRotationMatrix();
    };
    // Degrees by default; lowercase euler axes turn about the moving frame.
    EXPECT_TRUE(rotation("intrinsic")
                    .isApprox(about(90, Eigen::Vector3d::UnitX()) * about(90, Eigen::Vector3d::UnitY()), 1e-9));
    EXPECT_TRUE(rotation("turned").isApprox(about(90, Eigen::Vector3d::UnitZ()), 1e-9));
    EXPECT_TRUE((rotation("aimed") * Eigen::Vector3d::UnitZ()).isApprox(Eigen::Vector3d::UnitX(), 1e-9));
    EXPECT_TRUE(rotation("framed").isApprox(about(90, Eigen::Vector3d::UnitZ()), 1e-9));

    auto extrinsic = MjcfModel::read(root_.write("extrinsic.xml", R"(<mujoco><compiler eulerseq="XYZ"/><worldbody>
<body name="b" euler="90 90 0"><geom type="sphere" size="1"/></body></worldbody></mujoco>)"));
    ASSERT_TRUE(extrinsic) << extrinsic.unwrap_err();
    // Uppercase axes turn about the fixed frame.
    EXPECT_TRUE(extrinsic.unwrap().body("b")->pose.rotation.toRotationMatrix().isApprox(
        about(90, Eigen::Vector3d::UnitY()) * about(90, Eigen::Vector3d::UnitX()), 1e-9));
}

TEST_F(MJCFTest, FromtoPlacesAShapeBetweenTwoPoints) {
    auto model = read(R"(<body name="b"><geom name="bar" type="capsule" fromto="0 0 0 2 0 0" size="0.1"/></body>)");
    ASSERT_TRUE(model) << model.unwrap_err();
    const MjcfModel::Geom *bar = geomNamed(model.unwrap(), "bar");
    const auto &capsule = std::get<MjcfModel::Capsule>(bar->shape);
    EXPECT_DOUBLE_EQ(capsule.radius, 0.1);
    EXPECT_DOUBLE_EQ(capsule.half_length, 1.0);
    EXPECT_TRUE(bar->pose.position.isApprox(Eigen::Vector3d(1.0, 0.0, 0.0)));
    EXPECT_TRUE((bar->pose.rotation * Eigen::Vector3d::UnitZ()).isApprox(Eigen::Vector3d::UnitX(), 1e-9));
}

TEST_F(MJCFTest, IncludesExpandInPlace) {
    root_.write("leg.xml", R"(<mujoco><body name="leg"><joint name="hip"/><geom type="sphere" size="0.1"/></body>
</mujoco>)");
    auto model = read(R"(<include file="leg.xml"/>)");
    ASSERT_TRUE(model) << model.unwrap_err();
    EXPECT_NE(model.unwrap().body("leg"), nullptr);
    EXPECT_EQ(model.unwrap().sources.size(), 2U);
}

TEST_F(MJCFTest, JointsOfOneBodyEachTurnAboutTheirOwnAnchor) {
    auto model = read(R"(
<body name="arm">
  <joint name="first" axis="0 0 1"/>
  <joint name="second" pos="1 0 0" axis="0 0 1"/>
  <inertial mass="1" diaginertia="1 1 1"/>
  <site name="tip" pos="2 0 0"/>
</body>)");
    ASSERT_TRUE(model) << model.unwrap_err();
    auto root = spawnCompiledMjcf(world_, root_.path / "robot.xml");
    ASSERT_TRUE(root) << root.unwrap_err();
    Robot robot(world_, root.unwrap());
    ASSERT_EQ(robot.degreeOfFreedom(), 2);
    const world::Entity tip = robot.part("tip").expect("the site spawns");
    const auto tipAt = [&](f64 first, f64 second) {
        Eigen::VectorXd q = Eigen::VectorXd::Zero(robot.configLength());
        q(robot.stateOffset("first").first) = first;
        q(robot.stateOffset("second").first) = second;
        robot.setStateVector(q, Eigen::VectorXd::Zero(robot.degreeOfFreedom()));
        return robot.worldPose(tip).expect("the site is posed").translation();
    };
    EXPECT_TRUE(tipAt(0.0, 0.0).isApprox(Eigen::Vector3d(2.0, 0.0, 0.0), 1e-9));
    EXPECT_TRUE(tipAt(EIGEN_PI / 2, 0.0).isApprox(Eigen::Vector3d(0.0, 2.0, 0.0), 1e-9));
    EXPECT_TRUE(tipAt(0.0, EIGEN_PI / 2).isApprox(Eigen::Vector3d(1.0, 1.0, 0.0), 1e-9));
}

TEST_F(MJCFTest, InertiaFromGeomsFillsThemWithTheirDensitiesOrMasses) {
    auto model = read(R"(
<body name="b">
  <joint name="j"/>
  <geom type="sphere" size="0.1" density="500"/>
  <geom type="box" size="0.1 0.1 0.1" mass="2"/>
  <geom type="box" size="1 1 1" contype="0" conaffinity="0" density="0"/>
</body>)");
    ASSERT_TRUE(model) << model.unwrap_err();
    auto robot = split(model.unwrap());
    ASSERT_TRUE(robot) << robot.unwrap_err();
    ASSERT_EQ(robot.unwrap().bodies.size(), 1U);
    // The shapes' sizes are single precision.
    EXPECT_NEAR(robot.unwrap().bodies[0].second.inertia.mass, 500.0 * 4.0 / 3.0 * EIGEN_PI * 1e-3 + 2.0, 1e-6);
}

TEST_F(MJCFTest, ContypeAndConaffinityBecomeTheFilterAndGroupsAboveTwoAreNotDrawn) {
    auto model = read(R"(
<body name="b">
  <joint name="j"/>
  <geom name="seen" type="sphere" size="0.1" contype="2" conaffinity="5"/>
  <geom name="hidden" type="sphere" size="0.1" group="3"/>
  <geom name="ghost" type="sphere" size="0.1" contype="0" conaffinity="0"/>
</body>)");
    ASSERT_TRUE(model) << model.unwrap_err();
    auto robot = split(model.unwrap());
    ASSERT_TRUE(robot) << robot.unwrap_err();
    const PrefabAsset &prefab = robot.unwrap().prefab;
    ASSERT_EQ(prefab.collisions.size(), 2U);
    EXPECT_EQ(prefab.collisions[0].name, "seen");
    EXPECT_EQ(prefab.collisions[0].filter.groups, 2U | (5U << 16U));
    EXPECT_EQ(prefab.collisions[0].filter.mask, 5U | (2U << 16U));
    EXPECT_EQ(prefab.collisions[1].name, "hidden");
    std::vector<std::string> drawn;
    for (const PrefabAsset::Node &node : prefab.nodes) {
        if (!node.renderers.empty()) {
            drawn.push_back(node.name);
        }
    }
    EXPECT_EQ(drawn, (std::vector<std::string>{"seen", "ghost"}));

    auto wide = read(R"(<body name="b"><joint/><geom type="sphere" size="0.1" contype="65536"/></body>)");
    ASSERT_TRUE(wide) << wide.unwrap_err();
    EXPECT_TRUE(split(wide.unwrap()).is_err());
}

TEST_F(MJCFTest, ActuatorShortcutsBecomeMotorControls) {
    auto model = read(R"(
<body name="b">
  <joint name="push"/><joint name="hold" pos="0 0 1"/><joint name="spin" pos="0 0 2"/><joint name="bent" pos="0 0 3"/>
  <joint name="nudge" pos="0 0 4"/><joint name="pull" pos="0 0 5"/>
  <geom type="sphere" size="0.1"/>
</body>)",
                      R"(
<actuator>
  <motor joint="push" gear="3" forcerange="-6 6"/>
  <motor joint="nudge" gear="2" forcerange="-6 6" ctrlrange="-2 2"/>
  <motor joint="pull" ctrlrange="-1 2"/>
  <position joint="hold" kp="40" kv="2" forcerange="-9 9" ctrlrange="-1 1"/>
  <velocity joint="spin" kv="5"/>
  <general joint="bent" gainprm="2" biastype="affine" biasprm="0 -3 0"/>
</actuator>)");
    ASSERT_TRUE(model) << model.unwrap_err();
    auto bent = split(model.unwrap());
    ASSERT_TRUE(bent.is_err());
    EXPECT_NE(bent.unwrap_err().find("bent"), std::string::npos) << bent.unwrap_err();

    model.unwrap().actuators.pop_back();
    auto robot = split(model.unwrap());
    ASSERT_TRUE(robot) << robot.unwrap_err();
    const auto motor = [&](const std::string &joint) {
        for (const PrefabAsset::Actuator &actuator : robot.unwrap().prefab.actuators) {
            if (actuator.joint == joint) {
                for (const auto &[id, asset] : robot.unwrap().motors) {
                    if (id == actuator.motor) {
                        return std::make_pair(actuator, asset);
                    }
                }
            }
        }
        ADD_FAILURE() << joint << " has no motor";
        return std::make_pair(PrefabAsset::Actuator{}, physics::MotorAsset{});
    };
    const auto [push, push_motor] = motor("push");
    EXPECT_EQ(push_motor.control, physics::MotorControl::Torque);
    EXPECT_DOUBLE_EQ(push.gear, 3.0);
    EXPECT_DOUBLE_EQ(push_motor.effort_limit, 6.0);
    // A torque motor's symmetric control range is its effort limit; an asymmetric one stays a control range.
    const auto [nudge, nudge_motor] = motor("nudge");
    EXPECT_DOUBLE_EQ(nudge_motor.effort_limit, 2.0);
    EXPECT_FALSE(nudge.control_range);
    const auto [pull, pull_motor] = motor("pull");
    EXPECT_EQ(pull_motor.effort_limit, std::numeric_limits<f64>::infinity());
    ASSERT_TRUE(pull.control_range);
    EXPECT_DOUBLE_EQ(pull.control_range->lower, -1.0);
    const auto [hold, hold_motor] = motor("hold");
    EXPECT_EQ(hold_motor.control, physics::MotorControl::Position);
    EXPECT_DOUBLE_EQ(hold_motor.kp, 40.0);
    EXPECT_DOUBLE_EQ(hold_motor.kv, 2.0);
    EXPECT_DOUBLE_EQ(hold_motor.effort_limit, 9.0);
    ASSERT_TRUE(hold.control_range);
    EXPECT_DOUBLE_EQ(hold.control_range->upper, 1.0);
    const auto [spin, spin_motor] = motor("spin");
    EXPECT_EQ(spin_motor.control, physics::MotorControl::Velocity);
    EXPECT_DOUBLE_EQ(spin_motor.kv, 5.0);

    // A group replaces the document's actuator and drives joints it has none for.
    auto grouped = split(model.unwrap(), {{"push|bent", asset::AssetId("tests/servo"), none, none}});
    ASSERT_TRUE(grouped) << grouped.unwrap_err();
    EXPECT_EQ(grouped.unwrap().prefab.actuators.size(), 6U);
    for (const PrefabAsset::Actuator &actuator : grouped.unwrap().prefab.actuators) {
        if (actuator.joint == "push" || actuator.joint == "bent") {
            EXPECT_EQ(actuator.motor, asset::AssetId("tests/servo"));
        }
    }
}

/// test_equalities.py's parallelogram closed by a connect, its box welded where it starts, and a tendon and a joint
/// equality on the cranks, with the frames MuJoCo's compiler gives them at qpos0.
TEST_F(MJCFTest, EqualitiesAndFixedTendonsBecomeTheSkeletonsConstraints) {
    auto model = read(R"(
<body name="crank"><joint name="crank" axis="0 1 0"/>
  <inertial pos="0 0 -0.25" mass="0.5" diaginertia="0.01 0.01 0.001"/>
  <body name="coupler" pos="0 0 -0.5"><joint name="coupler" axis="0 1 0"/>
    <inertial pos="0.5 0 0" mass="1" diaginertia="0.001 0.08 0.08"/></body></body>
<body name="follower" pos="1 0 0"><joint name="follower" axis="0 1 0"/>
  <inertial pos="0 0 -0.25" mass="0.5" diaginertia="0.01 0.01 0.001"/></body>
<body name="box" pos="0 0 1"><freejoint/><inertial pos="0 0 0" mass="2" diaginertia="0.02 0.03 0.04"/></body>)",
                      R"(
<tendon><fixed name="t" range="-0.5 0.5" stiffness="3" damping="0.2" solreflimit="0.01 1">
  <joint joint="crank" coef="1"/><joint joint="coupler" coef="-2"/></fixed></tendon>
<equality>
  <connect body1="coupler" body2="follower" anchor="1 0 0"/>
  <weld body1="box" solref="0.02 1" solimp="0.9 0.95 0.001 0.5 2"/>
  <joint joint1="follower" joint2="crank" polycoef="0.1 2"/>
  <tendon tendon1="t"/>
</equality>)");
    ASSERT_TRUE(model) << model.unwrap_err();
    const MjcfModel &mjcf = model.unwrap();
    ASSERT_EQ(mjcf.loops.size(), 2U);
    EXPECT_TRUE(mjcf.loops[0].frame2.position.isApprox(Eigen::Vector3d(0.0, 0.0, -0.5), 1e-12));
    EXPECT_FALSE(mjcf.loops[0].softness);
    EXPECT_TRUE(mjcf.loops[1].frame1.position.isApprox(Eigen::Vector3d(0.0, 0.0, -1.0), 1e-12));
    ASSERT_TRUE(mjcf.loops[1].softness);
    ASSERT_EQ(mjcf.tendons.size(), 1U);
    EXPECT_EQ(mjcf.tendons[0].spring.lower, 0.0) << "the length at the joints' spring references";
    ASSERT_TRUE(mjcf.tendons[0].softness);
    EXPECT_EQ(mjcf.tendons[0].softness->solref, (std::array<f64, 2>{0.01, 1.0}));

    auto robot = split(mjcf);
    ASSERT_TRUE(robot) << robot.unwrap_err();
    const physics::ArticulationConstraints &constraints = robot.unwrap().skeletons.at(0).second.constraints;
    ASSERT_EQ(constraints.loops.size(), 2U);
    const physics::LoopConstraint &connect = constraints.loops[0];
    EXPECT_EQ(connect.kind, physics::LoopConstraint::Kind::Ball);
    EXPECT_EQ(connect.link_a, "coupler");
    ASSERT_TRUE(connect.link_b);
    EXPECT_EQ(*connect.link_b, "follower");
    EXPECT_TRUE(connect.frame_a.translation().isApprox(Eigen::Vector3d(1.0, 0.0, 0.0), 1e-12));
    EXPECT_TRUE(connect.frame_b.translation().isApprox(Eigen::Vector3d(0.0, 0.0, -0.5), 1e-12));
    const physics::LoopConstraint &weld = constraints.loops[1];
    EXPECT_EQ(weld.kind, physics::LoopConstraint::Kind::Weld);
    EXPECT_EQ(weld.link_a, "box");
    EXPECT_FALSE(weld.link_b) << "the world is the articulation's base";
    EXPECT_TRUE(weld.frame_b.translation().isZero(1e-12));
    ASSERT_EQ(constraints.tendons.size(), 1U);
    EXPECT_EQ(constraints.tendons[0].joints,
              (std::vector<std::pair<std::string, f64>>{{"crank", 1.0}, {"coupler", -2.0}}));
    ASSERT_TRUE(constraints.tendons[0].range);
    EXPECT_EQ(constraints.tendons[0].range->upper, 0.5);
    ASSERT_EQ(constraints.couplings.size(), 2U);
    EXPECT_EQ(constraints.couplings[0].kind, physics::Coupling::Kind::Joint);
    EXPECT_EQ(constraints.couplings[0].first, "follower");
    EXPECT_EQ(constraints.couplings[0].polynomial, (std::array<f64, 5>{0.1, 2.0, 0.0, 0.0, 0.0}));
    EXPECT_EQ(constraints.couplings[1].kind, physics::Coupling::Kind::Tendon);
    EXPECT_FALSE(constraints.couplings[1].second);

    auto root = spawnCompiledMjcf(world_, root_.path / "robot.xml");
    ASSERT_TRUE(root) << root.unwrap_err();
    const auto spawned = world_.get<physics::ArticulationConstraints>(root.unwrap());
    ASSERT_TRUE(spawned) << "the articulation's root takes the skeleton's constraints";
    EXPECT_EQ(spawned->get().loops.size(), 2U);
    EXPECT_EQ(spawned->get().couplings.size(), 2U);
}

TEST_F(MJCFTest, WhatTheEngineDoesNotSimulateIsAnError) {
    const std::string pair = R"(<body name="a"><joint name="j"/><geom type="sphere" size="0.1"/></body>
<body name="b"><joint name="k"/><geom type="sphere" size="0.1"/><site name="s"/></body>)";
    EXPECT_TRUE(read(pair, R"(<tendon><spatial name="t"><site site="s"/></spatial></tendon>)").is_err());
    EXPECT_TRUE(read(pair, R"(<equality><joint joint1="j" joint2="k" active="false"/></equality>)").is_err());
    EXPECT_TRUE(read(pair, R"(<equality><weld body1="a" body2="b" torquescale="0.5"/></equality>)").is_err());
    EXPECT_TRUE(read(pair, R"(<equality><connect body1="a" body2="b"/></equality>)").is_err()) << "no anchor";
    EXPECT_TRUE(read(pair, R"(<equality><joint joint1="j" joint2="missing"/></equality>)").is_err());
    EXPECT_TRUE(read(R"(<body name="a"><joint name="j"/><geom type="sphere" size="0.1"/>
<body name="b"><freejoint/><geom type="sphere" size="0.1"/></body></body>)")
                    .is_err());
    EXPECT_TRUE(read(R"(<body name="a"><joint name="j"/><geom type="ellipsoid" size="0.1 0.2 0.3"/></body>)").is_err());
    EXPECT_TRUE(read(R"(<body name="a"><joint name="j"/><geom type="sphere" size="0.1"/></body>)",
                     R"(<actuator><position joint="j" timeconst="0.1"/></actuator>)")
                    .is_err());
}

TEST_F(MJCFTest, AnMJCFTakesNoURDFOptions) {
    auto model = read(R"(<body name="a"><joint name="j"/><geom type="sphere" size="0.1"/></body>)");
    ASSERT_TRUE(model) << model.unwrap_err();
    EXPECT_TRUE(splitRobot(model.unwrap(), asset::AssetId("tests/robot"), RobotOptions{JointType::Fixed}, {},
                           primitiveSources())
                    .is_err());
}

TEST_F(MJCFTest, Go2ManifestParses) {
    auto manifest = RobotManifest::parse(go2_dir / "go2.robot.json");
    ASSERT_TRUE(manifest) << manifest.unwrap_err();
    EXPECT_EQ(manifest.unwrap().id, asset::AssetId("robots/go2"));
    auto description = readRobot(manifest.unwrap().source);
    ASSERT_TRUE(description) << description.unwrap_err();
    EXPECT_TRUE(std::holds_alternative<MjcfModel>(description.unwrap()));
    EXPECT_EQ(robotFiles(description.unwrap()).size(), 1U + 16U);
}

} // namespace

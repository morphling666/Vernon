#include "geometry/algorithm/quick_hull.h"
#include "geometry/surface_mesh/shapes.h"
#include "model/model_asset_providers.h"
#include "model/prefab_physics.h"
#include "physics/articulation.h"
#include "physics/physics_assets.h"
#include "physics/physics_traits.h"
#include "world/name.h"
#include "world/owned_by.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <limits>
#include <map>

namespace vernon {
namespace physics {
namespace {

using world::Entity;
using Rigid = utils::RigidTransform<f64, 3>;
using Rotation = utils::Rotation<f64, 3>;
using Shape = ColliderAsset::Shape;

Rigid pose(f64 angle, const Eigen::Vector3d &axis, const Eigen::Vector3d &translation = Eigen::Vector3d::Zero()) {
    return Rigid::from(Rotation::from(Eigen::AngleAxisd(angle, axis).toRotationMatrix()).unwrap(), translation)
        .unwrap();
}

BodyInertia inertia(f64 mass) {
    return {mass, Eigen::Vector3d(0.1, 0.2, 0.3).asDiagonal() * mass, Eigen::Vector3d(0.0, 0.0, -0.05)};
}

/// A base on a joint of type `base`, a thigh on a revolute hip and a foot on a prismatic ankle, as a URDF describes.
SkeletonAsset leg(JointType base = JointType::Fixed) {
    SkeletonAsset skeleton;
    skeleton.bones = {{"base", none, pose(0.3, Eigen::Vector3d::UnitZ(), {1.0, 0.0, 0.5})},
                      {"thigh", 0, pose(0.2, Eigen::Vector3d::UnitX(), {0.0, 0.1, 0.0})},
                      {"foot", 1, pose(0.0, Eigen::Vector3d::UnitX(), {0.0, 0.0, -0.3})}};
    SkeletonAsset::Joint hip{"hip", JointType::Revolute, Eigen::Vector3d::UnitY()};
    hip.range = Interval{-1.5, 0.5};
    hip.damping = 0.1;
    hip.frictionloss = 0.05;
    hip.stiffness = 2.0;
    hip.springref = -0.2;
    skeleton.joints = {{"base_mount", base}, hip, {"ankle", JointType::Prismatic, -Eigen::Vector3d::UnitZ()}};
    return skeleton;
}

/// A rubber capsule and a sphere of the default material.
ColliderAsset thighCollider() {
    return {{{geometry::Capsule3f(0.3F, 0.05F), pose(0.4, Eigen::Vector3d::UnitY(), {0.0, 0.0, -0.15}),
              asset::AssetId("materials/rubber")},
             {geometry::Sphere3f(0.08F), pose(0.0, Eigen::Vector3d::UnitX(), {0.0, 0.0, -0.3}), none}}};
}

ColliderAsset footCollider() { return {{{geometry::Box3f(Eigen::Vector3f(0.2F, 0.1F, 0.05F)), Rigid{}, none}}}; }

/// A box its pose turns about y, then about z, and raises off its node.
ColliderAsset crateCollider() {
    return {
        {{geometry::Box3f(Eigen::Vector3f(0.4F, 0.3F, 0.2F)),
          pose(0.1, Eigen::Vector3d::UnitY(), {0.05, 0.0, 0.0}) * pose(0.3, Eigen::Vector3d::UnitZ(), {0.0, 0.0, 0.1}),
          asset::AssetId("materials/wood")}}};
}

constexpr f64 crate_density = 500.0;

/// `shapes` all filled with `density`.
Result<BodyInertia, std::string> fillWith(f64 density, const std::vector<ColliderAsset::Shape> &shapes) {
    std::vector<FilledShape> filled;
    for (const ColliderAsset::Shape &shape : shapes) {
        filled.push_back({shape, density});
    }
    return fillInertia(filled);
}

/// A leg articulated on node `robot`, a static `shelf`, and a free `crate` on it whose mass fills its collider.
PrefabAsset simulated(const asset::AssetId &skeleton, bool on_node = true) {
    PrefabAsset prefab;
    prefab.nodes = {{"robot", std::monostate{}, pose(0.5, Eigen::Vector3d::UnitZ(), {2.0, 0.0, 0.0}), {}},
                    {"shelf", std::monostate{}, pose(0.2, Eigen::Vector3d::UnitZ(), {0.0, 3.0, 0.0}), {}},
                    {"crate", usize{1}, pose(0.4, Eigen::Vector3d::UnitX(), {0.0, 0.0, 1.0}), {}}};
    prefab.skeletons = {{skeleton, on_node ? Option<usize>(0) : Option<usize>(none)}};
    prefab.collisions = {{"thigh_collision", PrefabAsset::Bone{0, "thigh"}, asset::AssetId("robots/leg/thigh")},
                         {"foot_collision", PrefabAsset::Bone{0, "foot"}, asset::AssetId("robots/leg/foot")},
                         {"shelf_collision", usize{1}, asset::AssetId("props/crate")},
                         {"crate_collision", usize{2}, asset::AssetId("props/crate")}};
    prefab.bodies = {{PrefabAsset::Bone{0, "base"}, asset::AssetId("robots/leg/base")},
                     {PrefabAsset::Bone{0, "thigh"}, asset::AssetId("robots/leg/thigh")},
                     {PrefabAsset::Bone{0, "foot"}, asset::AssetId("robots/leg/foot")},
                     {usize{2}, none}};
    prefab.actuators = {{"hip_servo", 0, "hip", asset::AssetId("motors/servo"), 10.0, Interval{-1.0, 1.0}}};
    return prefab;
}

nlohmann::json servoJson() {
    return {{"schema_version", 1},
            {"type", "motor"},
            {"id", "motors/servo"},
            {"control", "position"},
            {"kp", 20.0},
            {"kv", 1.0},
            {"effort_limit", 3.0},
            {"rotor_inertia", 0.01},
            {"dc", {{"saturation_effort", 4.0}, {"velocity_limit", 30.0}}}};
}

nlohmann::json rubberJson() {
    return {{"schema_version", 2},
            {"type", "physics_material"},
            {"id", "materials/rubber"},
            {"contact",
             {{"static_friction", 1.2},
              {"dynamic_friction", 0.9},
              {"restitution", 0.6},
              {"torsional_friction", 0.01},
              {"friction_combine", "max"},
              {"restitution_combine", "min"},
              {"priority", 2}}},
            {"density", 1100.0},
            {"elastic", {{"young", 2e6}, {"poisson", 0.45}, {"damping", 0.01}}},
            {"shell", {{"thickness", 0.002}, {"bending", 1e-4}}},
            {"rod", {{"radius", 0.004}, {"bending", 5e-4}}}};
}

/// A material of density alone, filling the crate.
nlohmann::json woodJson() {
    return {{"schema_version", 2}, {"type", "physics_material"}, {"id", "materials/wood"}, {"density", crate_density}};
}

/// Each case changes a valid `json` so `parse` must fail with a message holding its text.
template <typename Parse>
void expectRejected(const nlohmann::json &valid, Parse parse,
                    const std::vector<std::pair<std::function<void(nlohmann::json &)>, std::string>> &cases) {
    ASSERT_TRUE(parse(valid));
    for (const auto &[mutate, message] : cases) {
        nlohmann::json json = valid;
        mutate(json);
        auto parsed = parse(json);
        ASSERT_FALSE(parsed) << message;
        EXPECT_NE(parsed.unwrap_err().find(message), std::string::npos) << parsed.unwrap_err();
    }
}

/// Each case changes a valid `value` so its `validate` must fail with a message holding its text.
template <typename T>
void expectInvalid(const T &valid, const std::vector<std::pair<std::function<void(T &)>, std::string>> &cases) {
    ASSERT_TRUE(valid.validate());
    for (const auto &[mutate, message] : cases) {
        T value = valid;
        mutate(value);
        auto checked = value.validate();
        ASSERT_FALSE(checked) << message;
        EXPECT_NE(checked.unwrap_err().find(message), std::string::npos) << checked.unwrap_err();
    }
}

TEST(PhysicsDocumentTest, MotorsParseTheirControlGainsAndLimits) {
    auto parsed = parseMotor(servoJson());
    ASSERT_TRUE(parsed) << parsed.unwrap_err();
    const auto &[id, motor] = parsed.unwrap();
    EXPECT_EQ(id.string(), "motors/servo");
    EXPECT_EQ(motor.control, MotorControl::Position);
    EXPECT_EQ(motor.kp, 20.0);
    EXPECT_EQ(motor.kv, 1.0);
    EXPECT_EQ(motor.effort_limit, 3.0);
    EXPECT_EQ(motor.rotor_inertia, 0.01);
    ASSERT_TRUE(motor.dc);
    EXPECT_EQ(motor.dc->saturation_effort, 4.0);
    EXPECT_EQ(motor.dc->velocity_limit, 30.0);

    auto torque = parseMotor({{"schema_version", 1}, {"type", "motor"}, {"id", "motors/t"}, {"control", "torque"}});
    ASSERT_TRUE(torque) << torque.unwrap_err();
    EXPECT_EQ(torque.unwrap().second.effort_limit, std::numeric_limits<f64>::infinity());
    EXPECT_FALSE(torque.unwrap().second.dc);

    expectRejected(servoJson(), parseMotor,
                   {{[](nlohmann::json &json) { json.erase("control"); }, "needs its control"},
                    {[](nlohmann::json &json) { json["control"] = "effort"; }, "control must be one of"},
                    {[](nlohmann::json &json) { json["kp"] = 0.0; }, "a position motor needs kp"},
                    {[](nlohmann::json &json) { json["kv"] = -1.0; }, "not negative"},
                    {[](nlohmann::json &json) { json["kp"] = "20"; }, "kp must be a number"},
                    {[](nlohmann::json &json) { json["control"] = "torque"; }, "a torque motor takes no gains"},
                    {[](nlohmann::json &json) { json["control"] = "velocity"; }, "takes no kp"},
                    {[](nlohmann::json &json) { json["effort_limit"] = 0.0; }, "effort_limit must be positive"},
                    {[](nlohmann::json &json) { json["rotor_inertia"] = -0.1; }, "rotor_inertia"},
                    {[](nlohmann::json &json) { json["dc"].erase("velocity_limit"); }, "dc must hold exactly"},
                    {[](nlohmann::json &json) { json["dc"]["gear"] = 1.0; }, "dc must hold exactly"},
                    {[](nlohmann::json &json) { json["dc"]["velocity_limit"] = 0.0; }, "DC motor"},
                    {[](nlohmann::json &json) { json["gear"] = 1.0; }, "unknown motor key 'gear'"},
                    {[](nlohmann::json &json) { json["type"] = "physics_material"; }, "type must be 'motor'"},
                    {[](nlohmann::json &json) { json["id"] = "/motors/servo"; }, "id must be an asset id"}});
}

TEST(PhysicsDocumentTest, PhysicsMaterialsParseTheirSections) {
    auto parsed = parsePhysicsMaterial(rubberJson());
    ASSERT_TRUE(parsed) << parsed.unwrap_err();
    const PhysicsMaterialAsset &rubber = parsed.unwrap().second;
    const ContactMaterial &material = rubber.contact;
    EXPECT_EQ(material.static_friction, 1.2);
    EXPECT_EQ(material.dynamic_friction, 0.9);
    EXPECT_EQ(material.rolling_friction, ContactMaterial{}.rolling_friction);
    EXPECT_EQ(material.torsional_friction, 0.01);
    EXPECT_EQ(material.restitution, 0.6);
    EXPECT_EQ(material.friction_combine, ContactMaterial::Max);
    EXPECT_EQ(material.restitution_combine, ContactMaterial::Min);
    EXPECT_EQ(material.priority, 2);
    EXPECT_EQ(material.hydroelastic_modulus, ContactMaterial{}.hydroelastic_modulus);
    ASSERT_TRUE(rubber.density);
    EXPECT_EQ(*rubber.density, 1100.0);
    ASSERT_TRUE(rubber.elastic);
    EXPECT_EQ(rubber.elastic->young, 2e6);
    EXPECT_EQ(rubber.elastic->poisson, 0.45);
    EXPECT_EQ(rubber.elastic->damping, 0.01);
    ASSERT_TRUE(rubber.shell);
    EXPECT_EQ(rubber.shell->thickness, 0.002);
    EXPECT_EQ(rubber.shell->bending, 1e-4);
    ASSERT_TRUE(rubber.rod);
    EXPECT_EQ(rubber.rod->radius, 0.004);
    EXPECT_EQ(rubber.rod->bending, 5e-4);

    nlohmann::json hydro = rubberJson();
    hydro["contact"]["hydroelastic_modulus"] = 1e6;
    hydro["contact"]["hydroelastic_thickness"] = 0.02;
    hydro["contact"]["hydroelastic_dissipation"] = 0.1;
    hydro["elastic"].erase("damping");
    auto soft = parsePhysicsMaterial(hydro);
    ASSERT_TRUE(soft) << soft.unwrap_err();
    EXPECT_EQ(soft.unwrap().second.contact.hydroelastic_modulus, 1e6);
    EXPECT_EQ(soft.unwrap().second.contact.hydroelastic_thickness, 0.02);
    EXPECT_EQ(soft.unwrap().second.contact.hydroelastic_dissipation, 0.1);
    EXPECT_EQ(soft.unwrap().second.elastic->damping, 0.0) << "an elastic section's damping is optional";

    auto bare = parsePhysicsMaterial({{"schema_version", 2}, {"type", "physics_material"}, {"id", "materials/bare"}});
    ASSERT_TRUE(bare) << bare.unwrap_err();
    EXPECT_EQ(bare.unwrap().second.contact.static_friction, ContactMaterial{}.static_friction);
    EXPECT_FALSE(bare.unwrap().second.density || bare.unwrap().second.elastic || bare.unwrap().second.shell ||
                 bare.unwrap().second.rod || bare.unwrap().second.granular)
        << "a section is present only where it is given";

    nlohmann::json sand = rubberJson();
    sand["granular"] = {{"friction_angle", 30.0}};
    auto granular = parsePhysicsMaterial(sand);
    ASSERT_TRUE(granular) << granular.unwrap_err();
    ASSERT_TRUE(granular.unwrap().second.granular);
    EXPECT_EQ(granular.unwrap().second.granular->friction_angle, 30.0);

    nlohmann::json foot = rubberJson();
    foot["contact"]["soft_constraint"] = {{"solref", {0.02, 1.0}}, {"solimp", {0.015, 1.0, 0.022, 0.5, 2.0}}};
    auto footed = parsePhysicsMaterial(foot);
    ASSERT_TRUE(footed) << footed.unwrap_err();
    const auto &soft_constraint = footed.unwrap().second.contact.soft_constraint;
    ASSERT_TRUE(soft_constraint);
    EXPECT_EQ(soft_constraint->solref, (std::array<f64, 2>{0.02, 1.0}));
    EXPECT_EQ(soft_constraint->solimp, (std::array<f64, 5>{0.015, 1.0, 0.022, 0.5, 2.0}));
    EXPECT_EQ(soft_constraint->impratio, 1.0) << "MuJoCo's default impratio";
    EXPECT_FALSE(rubber.contact.soft_constraint) << "a material without one is near-rigid";

    const auto contact = [](const char *key, nlohmann::json value) {
        return [key, value](nlohmann::json &json) { json["contact"][key] = value; };
    };
    expectRejected(
        rubberJson(), parsePhysicsMaterial,
        {{contact("restitution", 1.5), "restitution must lie in [0, 1]"},
         {contact("hydroelastic_thickness", 0.0), "thickness positive"},
         {contact("hydroelastic_modulus", -1.0), "hydroelastic modulus"},
         {contact("static_friction", -0.1), "frictions"},
         {contact("torsional_friction", -0.1), "frictions"},
         {contact("contact_damping", -1.0), "contact stiffness and damping"},
         {contact("friction_combine", "sum"), "friction_combine must be one of"},
         {contact("density", 1.0), "unknown contact key 'density'"},
         {[](nlohmann::json &json) { json["static_friction"] = 0.5; }, "unknown physics_material key"},
         {[](nlohmann::json &json) { json["plastic"] = nlohmann::json::object(); }, "unknown physics_material key"},
         {[](nlohmann::json &json) { json["granular"] = nlohmann::json::object(); },
          "granular needs its friction_angle"},
         {[](nlohmann::json &json) { json["granular"] = {{"friction_angle", 90.0}}; }, "friction angle must lie in"},
         {[](nlohmann::json &json) { json["schema_version"] = 1; }, "schema_version must be 2"},
         {[](nlohmann::json &json) { json["contact"] = 1.0; }, "contact must be an object"},
         {[](nlohmann::json &json) { json["density"] = 0.0; }, "density must be finite and positive"},
         {[](nlohmann::json &json) { json["density"] = "dense"; }, "density must be a number"},
         {[](nlohmann::json &json) { json["elastic"].erase("young"); }, "elastic needs its young"},
         {[](nlohmann::json &json) { json["elastic"]["poisson"] = 0.5; }, "Poisson ratio in [0, 0.5)"},
         {[](nlohmann::json &json) { json["elastic"]["young"] = -1.0; }, "Young's modulus"},
         {[](nlohmann::json &json) { json["elastic"]["shear"] = 1.0; }, "unknown elastic key 'shear'"},
         {[](nlohmann::json &json) { json["shell"].erase("bending"); }, "shell needs its bending"},
         {[](nlohmann::json &json) { json["shell"]["thickness"] = 0.0; }, "shell thickness"},
         {[](nlohmann::json &json) { json["rod"]["radius"] = "thin"; }, "rod radius must be a number"},
         {[](nlohmann::json &json) { json["rod"]["bending"] = -1.0; }, "rod radius must be finite"},
         {contact("priority", 1.5), "priority"},
         {contact("soft_constraint", {{"solref", {0.02, 1.0}}}), "soft_constraint needs its solimp"},
         {contact("soft_constraint", {{"solref", {0.02}}, {"solimp", {0.9, 0.95, 0.001, 0.5, 2.0}}}),
          "solref must be an array of 2 numbers"},
         {contact("soft_constraint", {{"solref", {0.02, -1.0}}, {"solimp", {0.9, 0.95, 0.001, 0.5, 2.0}}}),
          "a solref and a solimp MuJoCo accepts"},
         {contact("soft_constraint",
                  {{"solref", {0.02, 1.0}}, {"solimp", {0.9, 0.95, 0.001, 0.5, 2.0}}, {"impratio", 0.0}}),
          "finite and positive impratio"},
         {[](nlohmann::json &json) {
              json["contact"]["contact_stiffness"] = 1e4;
              json["contact"]["soft_constraint"] = {{"solref", {0.02, 1.0}}, {"solimp", {0.9, 0.95, 0.001, 0.5, 2.0}}};
          },
          "or its soft constraint, not both"}});
}

TEST(PhysicsDocumentTest, PhysicsMaterialsWriteWhatTheyParse) {
    nlohmann::json sand = rubberJson();
    sand["granular"] = {{"friction_angle", 30.0}};
    sand["contact"]["soft_constraint"] = {
        {"solref", {-2e4, -100.0}}, {"solimp", {0.9, 0.95, 0.001, 0.5, 2.0}}, {"impratio", 100.0}};
    const auto parsed = parsePhysicsMaterial(sand);
    ASSERT_TRUE(parsed) << parsed.unwrap_err();
    const auto &[id, material] = parsed.unwrap();
    const auto reparsed = parsePhysicsMaterial(physicsMaterialJson(id, material));
    ASSERT_TRUE(reparsed) << reparsed.unwrap_err();
    EXPECT_EQ(reparsed.unwrap().first, id);
    EXPECT_EQ(physicsMaterialJson(id, reparsed.unwrap().second), physicsMaterialJson(id, material));
}

TEST(PhysicsAssetValidateTest, CollidersAndBodiesRejectWhatNoSimulationCanUse) {
    expectInvalid<ColliderAsset>(
        thighCollider(),
        {{[](ColliderAsset &collider) { collider.shapes.clear(); }, "has no shape"},
         {[](ColliderAsset &collider) { collider.shapes[1].shape = geometry::Sphere3f(0.0F); }, "positive extents"},
         {[](ColliderAsset &collider) {
              collider.shapes[0].shape = geometry::Box3f(Eigen::Vector3f(0.2F, -0.1F, 0.05F));
          },
          "positive extents"},
         {[](ColliderAsset &collider) { collider.shapes[0].material = asset::AssetId("/rubber"); }, "Asset id"}});
    expectInvalid<BodyAsset>({inertia(2.0)},
                             {{[](BodyAsset &body) { body.inertia.mass = -1.0; }, "mass that is not negative"},
                              {[](BodyAsset &body) { body.inertia.center.x() = NAN; }, "must be finite"},
                              {[](BodyAsset &body) { body.inertia.rotational(0, 1) = 0.5; }, "not symmetric"}});
}

TEST(PhysicsAssetValidateTest, PrefabsRejectPhysicsAtNothingOrDrivingAJointTwice) {
    expectInvalid<PrefabAsset>(
        simulated(asset::AssetId("robots/leg")),
        {{[](PrefabAsset &prefab) { prefab.collisions[0].name.clear(); }, "a collision is unnamed"},
         {[](PrefabAsset &prefab) { prefab.collisions[2].at = usize{3}; }, "at a node or bone that does not exist"},
         {[](PrefabAsset &prefab) { prefab.collisions[0].at = PrefabAsset::Bone{1, "thigh"}; }, "does not exist"},
         {[](PrefabAsset &prefab) { prefab.collisions[0].collider = asset::AssetId("/thigh"); }, "Asset id"},
         {[](PrefabAsset &prefab) { prefab.bodies[3].at = PrefabAsset::Bone{0, ""}; }, "does not exist"},
         {[](PrefabAsset &prefab) { prefab.bodies[3].at = PrefabAsset::Bone{0, "foot"}; }, "two bodies are at one"},
         {[](PrefabAsset &prefab) { prefab.actuators[0].skeleton = 1; }, "a skeleton that does not exist"},
         {[](PrefabAsset &prefab) { prefab.actuators[0].gear = 0.0; }, "finite gear that is not zero"},
         {[](PrefabAsset &prefab) { prefab.actuators[0].control_range = Interval{1.0, -1.0}; }, "lower <= upper"},
         {[](PrefabAsset &prefab) { prefab.actuators[0].motor = asset::AssetId("/servo"); }, "Asset id"},
         {[](PrefabAsset &prefab) { prefab.actuators.push_back(prefab.actuators[0]); }, "named as another"},
         {[](PrefabAsset &prefab) {
              prefab.actuators.push_back(prefab.actuators[0]);
              prefab.actuators[1].name = "hip_servo_2";
          },
          "which another drives"}});
}

TEST(PhysicsAssetValidateTest, PrefabsRejectDeformablesThatCannotSpawnOrHoldNothing) {
    PrefabAsset hammock;
    hammock.nodes.push_back({"sheet", std::monostate{}, utils::RigidTransform<f64, 3>{}, {}});
    hammock.nodes.push_back({"post", std::monostate{}, utils::RigidTransform<f64, 3>{}, {}});
    hammock.collisions = {{"post", usize{1}, asset::AssetId("props/post")}};
    hammock.deformables = {{"sheet", 0, PrefabAsset::SimulationMesh::Triangles, asset::AssetId("hammock/meshes/sheet"),
                            asset::AssetId("hammock/derived/sheet"), asset::AssetId("materials/canvas"), none, 1.0}};
    hammock.attachments = {{"hem", 0, Eigen::Vector3d(-0.3, -0.3, 0.0), Eigen::Vector3d(0.3, -0.3, 0.0),
                            PrefabAsset::Place(usize{1}), 0.0}};
    ASSERT_TRUE(hammock.validate());
    expectInvalid<PrefabAsset>(
        hammock,
        {{[](PrefabAsset &prefab) { prefab.deformables.push_back(prefab.deformables[0]); }, "named as another"},
         {[](PrefabAsset &prefab) {
              prefab.deformables.push_back(prefab.deformables[0]);
              prefab.deformables[1].name = "second";
          },
          "shares its node"},
         {[](PrefabAsset &prefab) { prefab.deformables[0].node = 1; }, "with a collision or a body"},
         {[](PrefabAsset &prefab) { prefab.deformables[0].node = 2; }, "does not exist"},
         {[](PrefabAsset &prefab) { prefab.deformables[0].material = asset::AssetId("/canvas"); }, "Asset id"},
         {[](PrefabAsset &prefab) { prefab.deformables[0].mass = 0.0; }, "finite positive mass"},
         {[](PrefabAsset &prefab) { prefab.deformables[0].drag = -1.0; }, "drag that is not negative"},
         {[](PrefabAsset &prefab) { prefab.attachments[0].deformable = 1; }, "deformable that does not exist"},
         {[](PrefabAsset &prefab) { prefab.attachments[0].high.x() = -0.4; }, "low <= high"},
         {[](PrefabAsset &prefab) { prefab.attachments[0].to = PrefabAsset::Place(usize{0}); }, "its own node"},
         {[](PrefabAsset &prefab) { prefab.attachments[0].stiffness = NAN; }, "stiffness that is not negative"},
         {[](PrefabAsset &prefab) { prefab.attachments.push_back(prefab.attachments[0]); }, "named as another"}});
}

bool inside(const Shape &shape, const Eigen::Vector3d &world_point) {
    const Eigen::Vector3d point = shape.pose.rotation().matrix().transpose() * (world_point - shape.pose.translation());
    return std::visit(
        [&](const auto &value) {
            using Kind = std::decay_t<decltype(value)>;
            if constexpr (std::is_same_v<Kind, geometry::Sphere3f> || std::is_same_v<Kind, geometry::Box3f> ||
                          std::is_same_v<Kind, geometry::Capsule3f> || std::is_same_v<Kind, geometry::Cylinderf>) {
                return value.contain(point.cast<f32>(), 0.0F);
            } else {
                return false;
            }
        },
        shape.shape);
}

/// `fillInertia` summed over the cells of a grid across `[-extent, extent]^3` rather than integrated in closed form.
BodyInertia voxelInertia(f64 density, const std::vector<Shape> &shapes, f64 extent, int cells) {
    const f64 size = 2.0 * extent / cells;
    const f64 cell_mass = density * size * size * size;
    BodyInertia total;
    Eigen::Matrix3d about_origin = Eigen::Matrix3d::Zero();
    for (int x = 0; x < cells; ++x) {
        for (int y = 0; y < cells; ++y) {
            for (int z = 0; z < cells; ++z) {
                const Eigen::Vector3d point =
                    Eigen::Vector3d(x + 0.5, y + 0.5, z + 0.5) * size - Eigen::Vector3d::Constant(extent);
                for (const Shape &shape : shapes) {
                    if (inside(shape, point)) {
                        total.mass += cell_mass;
                        total.center += cell_mass * point;
                        about_origin +=
                            cell_mass * (point.squaredNorm() * Eigen::Matrix3d::Identity() - point * point.transpose());
                    }
                }
            }
        }
    }
    total.center /= total.mass;
    total.rotational = about_origin - total.mass * (total.center.squaredNorm() * Eigen::Matrix3d::Identity() -
                                                    total.center * total.center.transpose());
    return total;
}

TEST(FillInertiaTest, DensityFillsEachShapeWherePosesPutThem) {
    const std::vector<Shape> shapes = {
        {geometry::Sphere3f(0.12F), pose(0.0, Eigen::Vector3d::UnitX(), {0.3, 0.1, 0.0}), none},
        {geometry::Box3f(Eigen::Vector3f(0.3F, 0.2F, 0.1F)),
         pose(0.5, Eigen::Vector3d::UnitZ(), {-0.25, 0.0, 0.2}) *
             pose(0.7, Eigen::Vector3d(1.0, 1.0, 0.0).normalized(), {0.0, 0.0, 0.05}),
         none},
        {geometry::Capsule3f(0.2F, 0.1F),
         pose(0.6, Eigen::Vector3d::UnitX(), {0.0, -0.05, -0.3}) * pose(-EIGEN_PI / 2, Eigen::Vector3d::UnitX()), none},
        {geometry::Cylinderf(0.2F, 0.08F), pose(0.3, Eigen::Vector3d::UnitY(), {0.25, 0.25, 0.25}), none}};
    for (usize index = 0; index < shapes.size(); ++index) {
        for (usize other = index + 1; other < shapes.size(); ++other) {
            const BodyInertia apart = voxelInertia(1.0, {shapes[index], shapes[other]}, 0.5, 64);
            const BodyInertia first = voxelInertia(1.0, {shapes[index]}, 0.5, 64);
            const BodyInertia second = voxelInertia(1.0, {shapes[other]}, 0.5, 64);
            ASSERT_NEAR(apart.mass, first.mass + second.mass, 1e-9 * apart.mass) << "the test's shapes overlap";
        }
    }

    const BodyInertia filled = fillWith(800.0, shapes).unwrap();
    const BodyInertia voxels = voxelInertia(800.0, shapes, 0.5, 200);
    EXPECT_NEAR(filled.mass, voxels.mass, 0.01 * voxels.mass);
    EXPECT_LT((filled.center - voxels.center).norm(), 2e-3);
    EXPECT_LT((filled.rotational - voxels.rotational).norm(), 0.02 * voxels.rotational.norm())
        << filled.rotational << "\n\n"
        << voxels.rotational;
    for (const Shape &shape : shapes) {
        const BodyInertia one = fillWith(800.0, {shape}).unwrap();
        const BodyInertia expected = voxelInertia(800.0, {shape}, 0.5, 200);
        EXPECT_NEAR(one.mass, expected.mass, 0.01 * expected.mass) << "shape " << shape.shape.index();
        EXPECT_LT((one.rotational - expected.rotational).norm(), 0.02 * expected.rotational.norm())
            << "shape " << shape.shape.index() << "\n"
            << one.rotational << "\n\n"
            << expected.rotational;
    }
    EXPECT_EQ(fillWith(800.0, {}).unwrap().mass, 0.0);
}

geometry::ConvexHullf boxHull(const Eigen::Vector3d &size) {
    std::vector<Eigen::Vector3d> corners;
    for (u32 corner = 0; corner < 8; ++corner) {
        corners.push_back(size.cwiseProduct(Eigen::Vector3d(
            (corner & 1) != 0 ? 0.5 : -0.5, (corner & 2) != 0 ? 0.5 : -0.5, (corner & 4) != 0 ? 0.5 : -0.5)));
    }
    return geometry::ConvexHullf(geometry::QuickHull(corners).generate());
}

TEST(FillInertiaTest, AHullOfABoxWeighsAsTheBoxAndSurfacesHoldNoDensity) {
    const Rigid placed = pose(0.4, Eigen::Vector3d(1.0, 2.0, 3.0).normalized(), {0.1, -0.2, 0.3});
    const BodyInertia hull = fillWith(700.0, {{boxHull({0.3, 0.2, 0.1}), placed, none}}).unwrap();
    const BodyInertia box =
        fillWith(700.0, {{geometry::Box3f(Eigen::Vector3f(0.3F, 0.2F, 0.1F)), placed, none}}).unwrap();
    EXPECT_NEAR(hull.mass, box.mass, 1e-6 * box.mass);
    EXPECT_LT((hull.center - box.center).norm(), 1e-6);
    EXPECT_LT((hull.rotational - box.rotational).norm(), 1e-5 * box.rotational.norm());

    const std::vector<ColliderShape> surfaces = {
        geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()),
        geometry::Heightmapf(Eigen::MatrixXf::Zero(2, 2), Eigen::Vector2f::Ones())};
    for (const ColliderShape &surface : surfaces) {
        const auto filled = fillWith(700.0, {{surface, Rigid{}, none}});
        ASSERT_TRUE(filled.is_err());
        EXPECT_NE(filled.unwrap_err().find("cannot fill"), std::string::npos);
    }
}

TEST(PhysicsAssetValidateTest, HullsMeshesHeightmapsAndPlanesMustBeWellFormed) {
    const auto valid = [](ColliderShape shape) {
        return ColliderAsset{{{std::move(shape), Rigid{}, none}}}.validate();
    };
    EXPECT_TRUE(valid(boxHull({1.0, 1.0, 1.0})));
    EXPECT_TRUE(valid(geometry::Cylinderf(1.0F, 0.2F)));
    EXPECT_FALSE(valid(geometry::Cylinderf(0.0F, 0.2F)));
    EXPECT_TRUE(valid(geometry::Heightmapf(Eigen::MatrixXf::Zero(2, 3), Eigen::Vector2f::Ones())));
    EXPECT_FALSE(valid(geometry::Heightmapf(Eigen::MatrixXf::Zero(1, 3), Eigen::Vector2f::Ones())));
    EXPECT_FALSE(valid(geometry::Heightmapf(Eigen::MatrixXf::Zero(2, 2), Eigen::Vector2f(1.0F, 0.0F))));
    geometry::PlaneSurface3f slanted;
    slanted.normal = Eigen::Vector3f(1.0F, 1.0F, 0.0F);
    EXPECT_FALSE(valid(slanted));
    // an open surface is no hull
    const std::vector<Eigen::Vector3f> square{{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}};
    const std::vector<geometry::PointIndex> corners{geometry::PointIndex(0), geometry::PointIndex(1),
                                                    geometry::PointIndex(2), geometry::PointIndex(3)};
    auto open = geometry::SurfaceMesh::fromPolygons(square, {4}, corners);
    ASSERT_TRUE(open);
    EXPECT_FALSE(valid(geometry::ConvexHullf(open.unwrap())));
    EXPECT_TRUE(valid(geometry::TriangleMeshf(open.unwrap())));
}

TEST(PhysicsAssetValidateTest, EveryShapeKindRoundTripsThroughItsArtifact) {
    Eigen::MatrixXf heights(2, 3);
    heights << 0.0F, 0.5F, 1.0F, -1.0F, 0.25F, 2.0F;
    const std::vector<Eigen::Vector3f> square{{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}};
    const std::vector<geometry::PointIndex> corners{geometry::PointIndex(0), geometry::PointIndex(1),
                                                    geometry::PointIndex(2), geometry::PointIndex(3)};
    ColliderAsset collider{
        {{geometry::Cylinderf(1.0F, 0.2F), Rigid{}, none},
         {boxHull({0.3, 0.2, 0.1}), Rigid{}, none},
         {geometry::PlaneSurface3f(Eigen::Vector3f(0, 0, 2), Eigen::Vector3f::UnitY()), Rigid{}, none},
         {geometry::TriangleMeshf(geometry::SurfaceMesh::fromPolygons(square, {4}, corners).unwrap()), Rigid{}, none},
         {geometry::Heightmapf(heights, Eigen::Vector2f(0.5F, 2.0F)), Rigid{}, none},
         {geometry::SdfShape::cook(geometry::boxMesh(Eigen::Vector3f(0.3F, 0.2F, 0.1F)), 16).unwrap(), Rigid{}, none}}};
    BinarySerializer out;
    ASSERT_TRUE(encode(out, collider));
    ArtifactDecoder in{BinaryDeserializer(out.str()), {}};
    ColliderAsset decoded;
    decode(in, decoded);
    ASSERT_FALSE(in.failed()) << in.error();
    ASSERT_EQ(decoded.shapes.size(), collider.shapes.size());
    ASSERT_TRUE(decoded.validate());

    const auto &cylinder = std::get<geometry::Cylinderf>(decoded.shapes[0].shape);
    EXPECT_EQ(cylinder.length(), 1.0F);
    EXPECT_EQ(cylinder.radius(), 0.2F);
    const auto &hull = std::get<geometry::ConvexHullf>(decoded.shapes[1].shape);
    EXPECT_EQ(hull.positions(), std::get<geometry::ConvexHullf>(collider.shapes[1].shape).positions());
    const auto &plane = std::get<geometry::PlaneSurface3f>(decoded.shapes[2].shape);
    EXPECT_EQ(plane.normal, Eigen::Vector3f::UnitY());
    EXPECT_EQ(plane.distance, 0.0F);
    const auto &mesh = std::get<geometry::TriangleMeshf>(decoded.shapes[3].shape);
    EXPECT_EQ(mesh.triangleCount(), 2U);
    EXPECT_EQ(mesh.mesh().positions(), square);
    const auto &heightmap = std::get<geometry::Heightmapf>(decoded.shapes[4].shape);
    EXPECT_EQ(heightmap.heights(), heights);
    EXPECT_EQ(heightmap.cellSize(), Eigen::Vector2f(0.5F, 2.0F));
    const auto &field = std::get<geometry::SdfShape>(decoded.shapes[5].shape);
    const auto &cooked = std::get<geometry::SdfShape>(collider.shapes[5].shape);
    EXPECT_EQ(field.field().samples(), cooked.field().samples());
    EXPECT_EQ(field.field().index(), cooked.field().index());
    EXPECT_EQ(field.points(), cooked.points());
    EXPECT_EQ(field.spacing(), cooked.spacing());
}

TEST(FillInertiaTest, AnSdfShapeWeighsAsItsMesh) {
    const Rigid placed = pose(0.4, Eigen::Vector3d(1.0, 2.0, 3.0).normalized(), {0.1, -0.2, 0.3});
    const auto field = geometry::SdfShape::cook(geometry::boxMesh(Eigen::Vector3f(0.3F, 0.2F, 0.1F)), 16).unwrap();
    const BodyInertia filled = fillWith(700.0, {{field, placed, none}}).unwrap();
    const BodyInertia box =
        fillWith(700.0, {{geometry::Box3f(Eigen::Vector3f(0.3F, 0.2F, 0.1F)), placed, none}}).unwrap();
    EXPECT_NEAR(filled.mass, box.mass, 1e-6 * box.mass);
    EXPECT_LT((filled.center - box.center).norm(), 1e-6);
    EXPECT_LT((filled.rotational - box.rotational).norm(), 1e-5 * box.rotational.norm());
}

class PhysicsAssetsTest : public ::testing::Test {
protected:
    PhysicsAssetsTest() {
        const auto suffix = std::chrono::steady_clock::now().time_since_epoch().count();
        root_ = std::filesystem::temp_directory_path() / ("vernon_physics_assets_" + std::to_string(suffix));
        world_.addDerivation<TransformHierarchy>();
    }
    PhysicsAssetsTest(const PhysicsAssetsTest &) = delete;
    PhysicsAssetsTest &operator=(const PhysicsAssetsTest &) = delete;
    PhysicsAssetsTest(PhysicsAssetsTest &&) = delete;
    PhysicsAssetsTest &operator=(PhysicsAssetsTest &&) = delete;
    ~PhysicsAssetsTest() override { std::filesystem::remove_all(root_); }

    void SetUp() override {
        write("motors/servo.motor.json", servoJson());
        write("rubber.physics_material.json", rubberJson());
        write("wood.physics_material.json", woodJson());
        artifact(thighCollider(), "robots/leg/thigh.cooked.vcollider");
        artifact(footCollider(), "robots/leg/foot.cooked.vcollider");
        artifact(crateCollider(), "props/crate.cooked.vcollider");
        ColliderAsset plain = crateCollider();
        plain.shapes[0].material = none;
        artifact(plain, "props/plain_crate.cooked.vcollider");
        artifact(BodyAsset{inertia(4.0)}, "robots/leg/base.cooked.vbody");
        artifact(BodyAsset{inertia(2.0)}, "robots/leg/thigh.cooked.vbody");
        artifact(BodyAsset{inertia(0.5)}, "robots/leg/foot.cooked.vbody");
        artifact(BodyAsset{inertia(0.0)}, "props/massless.cooked.vbody");
    }
    void TearDown() override { asset::AssetService::destroy(); }

    void write(const std::string &file, const nlohmann::json &json) const {
        std::filesystem::create_directories((root_ / file).parent_path());
        std::ofstream(root_ / file) << json.dump(2);
    }

    template <typename T> void artifact(const T &asset, const std::string &file) const {
        std::filesystem::create_directories((root_ / file).parent_path());
        ASSERT_TRUE(writeArtifact(asset, 7, root_ / file));
    }

    Result<Unit, std::string> mount() const {
        asset::AssetServiceConfig config;
        if (auto added = addSceneAssetProviders(config); !added) {
            return added;
        }
        if (auto added = addPhysicsAssetProviders(config); !added) {
            return added;
        }
        config.mounts = {root_.string()};
        return asset::AssetService::init(std::move(config));
    }

    /// `simulated` on a new leg skeleton whose root joint is of type `base`.
    PrefabAsset robot(JointType base = JointType::Fixed, bool on_node = true) {
        auto provider = asset::AssetService::provider<SkeletonAssetProvider>();
        EXPECT_TRUE(provider) << provider.unwrap_err();
        const asset::AssetId skeleton("robots/leg/" + std::to_string(skeletons_++));
        EXPECT_TRUE(provider.unwrap().get().insert(skeleton, leg(base)));
        return simulated(skeleton, on_node);
    }

    Entity named(const SpawnedSkeleton &skeleton, const std::string &name) const {
        for (const auto *entities : {&skeleton.joints, &skeleton.bones}) {
            for (const Entity entity : *entities) {
                if (world_.get<world::Name>(entity)->get().value == name) {
                    return entity;
                }
            }
        }
        return {};
    }

    /// The colliders in `parent`, by name.
    std::map<std::string, Entity> collidersIn(Entity parent) {
        std::map<std::string, Entity> colliders;
        world_.each<Collider>([&](Entity entity, const Collider &) {
            if (world_.get<ParentFromLocal>(entity)->get().parent == parent) {
                colliders.emplace(world_.get<world::Name>(entity)->get().value, entity);
            }
        });
        return colliders;
    }

    Entity parentOf(Entity entity) const { return world_.get<ParentFromLocal>(entity)->get().parent; }

    template <typename T> usize count() {
        usize entities = 0;
        world_.each<T>([&](Entity, const T &) { ++entities; });
        return entities;
    }

    std::filesystem::path root_;
    usize skeletons_{0};
    world::World world_{world::WorldOptions{1}};
};

TEST_F(PhysicsAssetsTest, ProvidersServeMountedDocumentsAndArtifacts) {
    ASSERT_TRUE(mount());
    auto motor = asset::AssetService::load<MotorAsset>(asset::AssetId("motors/servo"));
    ASSERT_TRUE(motor) << motor.unwrap_err();
    EXPECT_EQ(motor.unwrap()->kp, 20.0);
    auto material = asset::AssetService::load<PhysicsMaterialAsset>(asset::AssetId("materials/rubber"));
    ASSERT_TRUE(material) << material.unwrap_err();
    EXPECT_EQ(material.unwrap()->contact.static_friction, 1.2);
    auto wood = asset::AssetService::load<PhysicsMaterialAsset>(asset::AssetId("materials/wood"));
    ASSERT_TRUE(wood) << wood.unwrap_err();
    EXPECT_EQ(wood.unwrap()->density.value_or(0.0), crate_density);
    auto collider = asset::AssetService::load<ColliderAsset>(asset::AssetId("robots/leg/thigh"));
    ASSERT_TRUE(collider) << collider.unwrap_err();
    EXPECT_EQ(collider.unwrap()->shapes.size(), 2U);
    auto body = asset::AssetService::load<BodyAsset>(asset::AssetId("robots/leg/base"));
    ASSERT_TRUE(body) << body.unwrap_err();
    EXPECT_EQ(body.unwrap()->inertia.mass, 4.0);
    EXPECT_FALSE(asset::AssetService::load<MotorAsset>(asset::AssetId("motors/missing")));
    asset::AssetService::destroy();

    write("other/servo.motor.json", servoJson());
    auto mounted = mount();
    ASSERT_FALSE(mounted);
    EXPECT_NE(mounted.unwrap_err().find("Duplicate .motor.json asset id: motors/servo"), std::string::npos)
        << mounted.unwrap_err();
}

TEST_F(PhysicsAssetsTest, ArtifactsKeepEveryShapeAndMass) {
    auto loaded = readArtifact<ColliderAsset>(root_ / "robots/leg/thigh.cooked.vcollider", 7);
    ASSERT_TRUE(loaded) << loaded.unwrap_err();
    const ColliderAsset original = thighCollider();
    const ColliderAsset &collider = loaded.unwrap();
    ASSERT_EQ(collider.shapes.size(), original.shapes.size());
    for (usize index = 0; index < original.shapes.size(); ++index) {
        const Shape &shape = collider.shapes[index];
        const Shape &expected = original.shapes[index];
        ASSERT_EQ(shape.shape.index(), expected.shape.index());
        EXPECT_TRUE(shape.pose.matrix().isApprox(expected.pose.matrix()));
        EXPECT_EQ(shape.material.has_value(), expected.material.has_value());
        if (shape.material && expected.material) {
            EXPECT_EQ(shape.material->string(), expected.material->string());
        }
    }
    const auto &capsule = std::get<geometry::Capsule3f>(collider.shapes[0].shape);
    EXPECT_EQ(capsule.radius(), 0.05F);
    EXPECT_EQ(capsule.length(), 0.3F);
    EXPECT_EQ(std::get<geometry::Sphere3f>(collider.shapes[1].shape).radius(), 0.08F);

    auto crate = readArtifact<ColliderAsset>(root_ / "props/crate.cooked.vcollider");
    ASSERT_TRUE(crate) << crate.unwrap_err();
    const auto &box = std::get<geometry::Box3f>(crate.unwrap().shapes[0].shape);
    const ColliderAsset expected_crate = crateCollider();
    const auto &expected_box = std::get<geometry::Box3f>(expected_crate.shapes[0].shape);
    EXPECT_EQ(box.size(), expected_box.size());
    EXPECT_TRUE(crate.unwrap().shapes[0].pose.linear().isApprox(expected_crate.shapes[0].pose.linear()));
    EXPECT_TRUE(crate.unwrap().shapes[0].pose.translation().isApprox(expected_crate.shapes[0].pose.translation()));

    auto thigh = readArtifact<BodyAsset>(root_ / "robots/leg/thigh.cooked.vbody");
    ASSERT_TRUE(thigh) << thigh.unwrap_err();
    const BodyInertia &mass = thigh.unwrap().inertia;
    EXPECT_EQ(mass.mass, inertia(2.0).mass);
    EXPECT_EQ(mass.rotational, inertia(2.0).rotational);
    EXPECT_EQ(mass.center, inertia(2.0).center);
}

TEST_F(PhysicsAssetsTest, EveryCutArtifactIsRejected) {
    const auto cuts = [&](const std::string &file, auto read) {
        std::ifstream input(root_ / file, std::ios::binary);
        const std::string whole((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
        input.close();
        const std::filesystem::path path = root_ / ("cut" + std::filesystem::path(file).extension().string());
        for (usize length = 24; length < whole.size(); ++length) {
            std::string cut = whole.substr(0, length);
            const u64 body_size = length - 24;
            for (usize byte = 0; byte < 8; ++byte) {
                cut[16 + byte] = static_cast<char>(body_size >> (8U * byte));
            }
            std::ofstream(path, std::ios::binary | std::ios::trunc) << cut;
            EXPECT_FALSE(read(path)) << file << " cut to " << length;
        }
    };
    cuts("robots/leg/thigh.cooked.vcollider", [](const auto &path) { return readArtifact<ColliderAsset>(path); });
    cuts("robots/leg/thigh.cooked.vbody", [](const auto &path) { return readArtifact<BodyAsset>(path); });
}

TEST_F(PhysicsAssetsTest, BoneBodiesBecomeAnArticulationOfTheirSkeleton) {
    ASSERT_TRUE(mount());
    const PrefabAsset prefab = robot();
    auto spawned = spawn(world_, prefab);
    ASSERT_TRUE(spawned) << spawned.unwrap_err();
    const SpawnedSkeleton &skeleton = spawned.unwrap().skeletons[0];
    std::vector<Eigen::Matrix4d> rest;
    for (const Entity bone : skeleton.bones) {
        rest.push_back(utils::matrix(world_.get<WorldFromLocal>(bone)->get().transform));
    }
    auto simulated = spawnPhysics(world_, prefab, spawned.unwrap());
    ASSERT_TRUE(simulated) << simulated.unwrap_err();

    const Entity robot_node = spawned.unwrap().nodes[0];
    const auto articulation = world_.get<Articulation>(robot_node);
    ASSERT_TRUE(articulation);
    EXPECT_EQ(articulation->get().model->kinematicGraph().degreeOfFreedom(), 2);
    const std::array<f64, 3> masses{4.0, 2.0, 0.5};
    for (usize bone = 0; bone < skeleton.bones.size(); ++bone) {
        const auto body = world_.get<BodyInertia>(skeleton.bones[bone]);
        ASSERT_TRUE(body);
        EXPECT_EQ(body->get().mass, masses[bone]);
        EXPECT_EQ(body->get().center, inertia(masses[bone]).center);
        EXPECT_FALSE(world_.has<RigidMotion>(skeleton.bones[bone]));
        EXPECT_TRUE(
            utils::matrix(world_.get<WorldFromLocal>(skeleton.bones[bone])->get().transform).isApprox(rest[bone], 1e-9))
            << "bone " << bone << " moved when it was simulated at rest";
    }

    const auto base = world_.get<Joint>(named(skeleton, "base_mount"));
    ASSERT_TRUE(base);
    EXPECT_EQ(base->get().param.type(), kinematics::JointParamType::Fixed);
    const Entity hip_entity = named(skeleton, "hip");
    const auto hip = world_.get<Joint>(hip_entity);
    ASSERT_TRUE(hip);
    const auto *revolute = hip->get().param.as<kinematics::RevoluteJointParam>();
    ASSERT_NE(revolute, nullptr);
    EXPECT_EQ(revolute->axis(), Eigen::Vector3f::UnitY());
    EXPECT_EQ(revolute->limit().lower, -1.5);
    EXPECT_EQ(revolute->limit().upper, 0.5);
    EXPECT_EQ(hip->get().dynamics.damping, 0.1);
    EXPECT_EQ(hip->get().dynamics.frictionloss, 0.05);
    EXPECT_EQ(hip->get().dynamics.stiffness, 2.0);
    EXPECT_EQ(hip->get().dynamics.springref, -0.2);
    EXPECT_DOUBLE_EQ(hip->get().dynamics.armature, 10.0 * 10.0 * 0.01);
    const auto ankle = world_.get<Joint>(named(skeleton, "ankle"));
    ASSERT_TRUE(ankle);
    const auto *prismatic = ankle->get().param.as<kinematics::PrismaticJointParam>();
    ASSERT_NE(prismatic, nullptr);
    EXPECT_EQ(prismatic->axis(), -Eigen::Vector3f::UnitZ());
    EXPECT_FALSE(prismatic->limit().hasLowerUpperLimit());
    EXPECT_EQ(ankle->get().dynamics.armature, 0.0);

    const auto actuator = world_.get<Actuator>(hip_entity);
    ASSERT_TRUE(actuator);
    EXPECT_EQ(actuator->get().name, "hip_servo");
    EXPECT_EQ(actuator->get().gear, 10.0);
    EXPECT_EQ(actuator->get().motor.kp, 20.0);
    ASSERT_TRUE(actuator->get().control_range);
    EXPECT_EQ(actuator->get().control_range->upper, 1.0);
    EXPECT_FALSE(world_.has<Actuator>(named(skeleton, "ankle")));

    const std::map<std::string, Entity> colliders = collidersIn(skeleton.bones[1]);
    ASSERT_EQ(colliders.size(), 2U);
    const ColliderAsset thigh = thighCollider();
    for (usize index = 0; index < thigh.shapes.size(); ++index) {
        const auto found = colliders.find("thigh_collision_" + std::to_string(index));
        ASSERT_NE(found, colliders.end()) << index;
        EXPECT_EQ(world_.get<Collider>(found->second)->get().shape.index(), thigh.shapes[index].shape.index());
        EXPECT_TRUE(utils::matrix(world_.get<ParentFromLocal>(found->second)->get().transform)
                        .isApprox(thigh.shapes[index].pose.matrix()));
        EXPECT_EQ(world_.get<Collider>(found->second)->get().material.static_friction,
                  index == 0 ? 1.2 : ContactMaterial{}.static_friction);
    }
    EXPECT_EQ(collidersIn(skeleton.bones[2]).size(), 1U);
}

TEST_F(PhysicsAssetsTest, AFreeRootJointGivesTheArticulationAFloatingBase) {
    ASSERT_TRUE(mount());
    const PrefabAsset prefab = robot(JointType::Free);
    auto spawned = spawn(world_, prefab);
    ASSERT_TRUE(spawned) << spawned.unwrap_err();
    ASSERT_TRUE(spawnPhysics(world_, prefab, spawned.unwrap()));
    const auto articulation = world_.get<Articulation>(spawned.unwrap().nodes[0]);
    ASSERT_TRUE(articulation);
    EXPECT_EQ(articulation->get().model->kinematicGraph().degreeOfFreedom(), 8);
    EXPECT_EQ(world_.get<Joint>(spawned.unwrap().skeletons[0].joints[0])->get().param.type(),
              kinematics::JointParamType::Floating);
}

TEST_F(PhysicsAssetsTest, NodeBodiesLeaveTheirParentsAsFreeBodiesAndCollidersAloneAreStatic) {
    ASSERT_TRUE(mount());
    const PrefabAsset prefab = robot();
    auto spawned = spawn(world_, prefab);
    ASSERT_TRUE(spawned) << spawned.unwrap_err();
    const Entity shelf = spawned.unwrap().nodes[1];
    const Entity crate = spawned.unwrap().nodes[2];
    ASSERT_EQ(parentOf(crate), shelf);
    const Eigen::Matrix4d crate_world = utils::matrix(world_.get<WorldFromLocal>(crate)->get().transform);
    const auto owner = world_.get<world::OwnedBy>(crate);
    const Entity owned_by = owner ? owner->get().owner : Entity{};
    ASSERT_TRUE(spawnPhysics(world_, prefab, spawned.unwrap()));

    EXPECT_FALSE(parentOf(crate).valid());
    EXPECT_TRUE(utils::matrix(world_.get<ParentFromLocal>(crate)->get().transform).isApprox(crate_world, 1e-12));
    const auto kept = world_.get<world::OwnedBy>(crate);
    EXPECT_EQ(kept ? kept->get().owner : Entity{}, owned_by);
    EXPECT_TRUE(world_.has<RigidMotion>(crate));
    auto free_body = FreeBody::cast(world_, crate);
    ASSERT_TRUE(free_body) << free_body.unwrap_err();
    EXPECT_TRUE(free_body.unwrap().rigid());
    const BodyInertia filled = fillWith(crate_density, crateCollider().shapes).unwrap();
    EXPECT_GT(filled.mass, 0.0);
    EXPECT_EQ(free_body.unwrap().inertia().mass, filled.mass);
    EXPECT_EQ(free_body.unwrap().inertia().rotational, filled.rotational);
    EXPECT_EQ(free_body.unwrap().inertia().center, filled.center);
    // A collider of one shape is named as its collision, unlike the thigh's two.
    ASSERT_EQ(collidersIn(crate).count("crate_collision"), 1U);

    EXPECT_EQ(collidersIn(shelf).count("shelf_collision"), 1U);
    EXPECT_FALSE(world_.has<BodyInertia>(shelf));
    EXPECT_FALSE(parentOf(shelf).valid());
}

TEST_F(PhysicsAssetsTest, FailingToSimulateChangesNothing) {
    ASSERT_TRUE(mount());
    const auto changed = [&](const std::function<void(PrefabAsset &)> &change, JointType base = JointType::Fixed) {
        PrefabAsset prefab = robot(base);
        change(prefab);
        return prefab;
    };
    const std::vector<std::pair<PrefabAsset, std::string>> cases = {
        {changed([](PrefabAsset &prefab) { prefab.actuators[0].motor = asset::AssetId("motors/missing"); }),
         "actuator hip_servo: Unknown .motor.json asset id: motors/missing"},
        {changed([](PrefabAsset &prefab) { prefab.actuators[0].joint = "knee"; }), "has no joint knee"},
        {changed([](PrefabAsset &prefab) { prefab.actuators[0].joint = "base_mount"; }),
         "joint base_mount is not a revolute or prismatic joint moving a body"},
        {changed([](PrefabAsset &prefab) { prefab.bodies[2].at = PrefabAsset::Bone{0, "tail"}; }), "has no bone tail"},
        {changed([](PrefabAsset &prefab) { prefab.collisions[1].collider = asset::AssetId("props/absent"); }),
         "collision foot_collision: Unknown .cooked.vcollider asset id: props/absent"},
        {changed([](PrefabAsset &prefab) { prefab.bodies[0].body = asset::AssetId("props/absent"); }),
         "the body at bone base of skeleton"},
        {changed([](PrefabAsset &prefab) { prefab.collisions.pop_back(); }),
         "the body at node crate: a body without a .vbody has no collider to fill"},
        {changed([](PrefabAsset &prefab) { prefab.collisions[3].collider = asset::AssetId("props/plain_crate"); }),
         "the body at node crate: a body without a .vbody has a collider whose material gives no density"},
        {changed([](PrefabAsset &prefab) { prefab.bodies[3].body = asset::AssetId("props/massless"); }),
         "a free body needs a positive mass"},
        {changed([](PrefabAsset &prefab) {
             prefab.nodes[1].parent_from_local =
                 utils::SimilarityTransform<f64, 3>::from(Rotation{}, 2.0, Eigen::Vector3d::Zero()).unwrap();
         }),
         "a free body needs a rigid world pose"},
        {changed([](PrefabAsset &prefab) {
             prefab.bodies.erase(prefab.bodies.begin() + 1);
             prefab.actuators.clear();
         }),
         "bone foot hangs from bone thigh, which has no body"},
        {changed([](PrefabAsset &) {}, JointType::Affine), "bone base is moved by an affine joint"},
        {changed([](PrefabAsset &prefab) { prefab.bodies[3] = {usize{0}, asset::AssetId("robots/leg/base")}; }),
         "is already the root of an articulation or a free body"},
        {changed([](PrefabAsset &prefab) { prefab.skeletons[0].node = none; }), "is attached to no entity"},
    };
    for (const auto &[prefab, message] : cases) {
        auto spawned = spawn(world_, prefab);
        ASSERT_TRUE(spawned) << spawned.unwrap_err();
        const usize entities = count<world::Name>();
        auto simulated = spawnPhysics(world_, prefab, spawned.unwrap());
        ASSERT_FALSE(simulated) << message;
        EXPECT_NE(simulated.unwrap_err().find(message), std::string::npos) << simulated.unwrap_err();
        EXPECT_EQ(count<world::Name>(), entities);
        EXPECT_EQ(count<BodyInertia>(), 0U);
        EXPECT_EQ(count<RigidMotion>(), 0U);
        EXPECT_EQ(count<Collider>(), 0U);
        EXPECT_EQ(count<Joint>(), 0U);
        EXPECT_EQ(count<Actuator>(), 0U);
        EXPECT_EQ(count<Articulation>(), 0U);
        EXPECT_EQ(parentOf(spawned.unwrap().nodes[2]), spawned.unwrap().nodes[1]);
    }

    const PrefabAsset prefab = robot();
    auto spawned = spawn(world_, prefab);
    ASSERT_TRUE(spawned) << spawned.unwrap_err();
    ASSERT_TRUE(spawnPhysics(world_, prefab, spawned.unwrap()));
    auto again = spawnPhysics(world_, prefab, spawned.unwrap());
    ASSERT_FALSE(again);
    EXPECT_NE(again.unwrap_err().find("is already the root of an articulation"), std::string::npos)
        << again.unwrap_err();
}

TEST_F(PhysicsAssetsTest, FailingToSpawnSimulatedLeavesNothing) {
    ASSERT_TRUE(mount());
    PrefabAsset prefab = robot();
    prefab.actuators[0].motor = asset::AssetId("motors/missing");
    auto spawned = spawnSimulated(world_, prefab);
    ASSERT_FALSE(spawned);
    EXPECT_NE(spawned.unwrap_err().find("motors/missing"), std::string::npos) << spawned.unwrap_err();
    EXPECT_EQ(count<world::Name>(), 0U);
    auto valid = world_.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();

    // A skeleton attached to the prefab's parent is a root too.
    prefab = robot();
    prefab.skeletons[0].node = none;
    ASSERT_FALSE(spawnSimulated(world_, prefab));
    EXPECT_EQ(count<world::Name>(), 0U);

    ASSERT_TRUE(spawnSimulated(world_, robot()));
    EXPECT_EQ(count<Articulation>(), 1U);
}

} // namespace
} // namespace physics
} // namespace vernon

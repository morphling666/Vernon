#include "animation/skin_animation_system.h"
#include "env.h"
#include "geometry/surface_mesh/shapes.h"
#include "model/mesh_build.h"
#include "model/model.h"
#include "model/model_asset_providers.h"
#include "physics/kinematics/jacobian_ik.h"
#include "render/material/asset/material_provider.h"
#include "scene/render_records.h"
#include "world/name.h"
#include "world/owned_by.h"

#include <Eigen/Geometry>
#include <gtest/gtest.h>

namespace vernon {
namespace {

using world::Entity;
using Vector = Eigen::Vector3d;
using Rotation = utils::Rotation<f64, 3>;
using Rigid = utils::RigidTransform<f64, 3>;
using VectorScale = utils::VectorScaleTransform<f64, 3>;

Rotation about(const Vector &axis, f64 radians) {
    return Rotation::from(Eigen::AngleAxisd(radians, axis.normalized()).toRotationMatrix()).unwrap();
}

ImportedNode node(std::string name, Option<usize> parent, SpaceTransform parent_from_local) {
    ImportedNode imported;
    imported.name = std::move(name);
    imported.parent = parent;
    imported.parent_from_local = std::move(parent_from_local);
    return imported;
}

ImportedRenderer renderer(std::string name, usize mesh, Option<usize> skin = none) {
    ImportedRenderer drawn;
    drawn.name = std::move(name);
    drawn.mesh = mesh;
    drawn.skin = skin;
    return drawn;
}

/// The node's transform composed with its ancestors'.
Eigen::Matrix4d sceneFromLocal(const ImportedScene &scene, usize index) {
    Eigen::Matrix4d transform = utils::matrix(scene.nodes[index].parent_from_local);
    for (Option<usize> parent = scene.nodes[index].parent; parent; parent = scene.nodes[*parent].parent) {
        transform = utils::matrix(scene.nodes[*parent].parent_from_local) * transform;
    }
    return transform;
}

/// A plane whose points both joints weight equally.
render::Geometry skinnedPlane() {
    geometry::SurfaceMesh mesh = geometry::planeMesh(1.0F, 1.0F);
    const usize points = mesh.pointCount();
    mesh.attributes().writable(geometry::attributes::joint_indices).expect("a plane has no joints").get() =
        std::vector<Eigen::Vector4i>(points, Eigen::Vector4i(0, 1, 0, 0));
    mesh.attributes().writable(geometry::attributes::joint_weights).expect("a plane has no weights").get() =
        std::vector<Eigen::Vector4f>(points, Eigen::Vector4f(0.5F, 0.5F, 0.0F, 0.0F));
    return buildGeometry(std::move(mesh)).expect("a skinned plane builds");
}

constexpr usize armature_node = 0;
constexpr usize hips_node = 1;
constexpr usize hand_node = 2;
constexpr usize body_node = 3;
constexpr usize sword_node = 4;

/// An armature scaled to centimeters, with a hips joint and a hand joint under it. The body is skinned to both, the
/// sword is held in the hand, the hand joint itself draws a ring, and the "wave" clip turns the hand and moves the
/// sword.
ImportedScene rig() {
    ImportedScene scene;
    scene.nodes.push_back(
        node("armature", none,
             VectorScale::from(about(Vector::UnitX(), 0.4), Vector::Constant(0.01), Vector(0.0, 0.0, 1.0)).unwrap()));
    scene.nodes.push_back(
        node("hips", armature_node,
             VectorScale::from(about(Vector::UnitY(), 0.5), Vector(1.0, 2.0, 1.0), Vector(0.0, 100.0, 0.0)).unwrap()));
    scene.nodes.push_back(
        node("hand", hips_node,
             VectorScale::from(about(Vector::UnitZ(), 0.2), Vector::Constant(3.0), Vector(0.0, 50.0, 0.0)).unwrap()));
    scene.nodes.push_back(
        node("body", armature_node, Rigid::from(about(Vector::UnitZ(), 0.1), Vector(1, 0, 0)).unwrap()));
    scene.nodes.push_back(node("sword", hand_node, Rigid::from(about(Vector::UnitY(), 0.7), Vector(0, 2, 0)).unwrap()));
    scene.meshes.push_back({"skin", skinnedPlane()});
    scene.meshes.push_back({"box", buildGeometry(geometry::boxMesh()).expect("a box builds")});
    scene.nodes[body_node].renderers.push_back(renderer("body", 0, 0));
    scene.nodes[sword_node].renderers.push_back(renderer("blade", 1));
    scene.nodes[hand_node].renderers.push_back(renderer("ring", 1));
    scene.skins.push_back({{hips_node, hand_node}, {Eigen::Matrix4d::Identity(), Eigen::Matrix4d::Identity()}});
    ImportedSkeleton skeleton;
    skeleton.joints.push_back({hips_node, none});
    skeleton.joints.push_back({hand_node, 0});
    scene.skeletons.push_back(std::move(skeleton));

    const Eigen::Quaterniond turn(Eigen::AngleAxisd(1.0, Vector::UnitX()));
    ImportedClip clip;
    clip.name = "wave";
    KeyFrame rotation;
    rotation.channel = TransformChannel::Rotation;
    rotation.timeStamp = {0.0F};
    rotation.transform = {Eigen::Vector4f(static_cast<f32>(turn.x()), static_cast<f32>(turn.y()),
                                          static_cast<f32>(turn.z()), static_cast<f32>(turn.w()))};
    clip.channels.push_back({hand_node, rotation});
    KeyFrame translation;
    translation.channel = TransformChannel::Translation;
    translation.timeStamp = {0.0F};
    translation.transform = {Eigen::Vector3f(0.0F, 3.0F, 0.0F)};
    clip.channels.push_back({sword_node, translation});
    scene.clips.push_back(std::move(clip));
    return scene;
}

const asset::AssetId rig_id("tests/rig");

/// `bones`, each moved by an affine joint of its name, as a skin skeleton is.
SkeletonAsset skinSkeleton(std::vector<SkeletonAsset::Bone> bones) {
    SkeletonAsset skeleton;
    for (const SkeletonAsset::Bone &bone : bones) {
        skeleton.joints.push_back({bone.name});
    }
    skeleton.bones = std::move(bones);
    return skeleton;
}

/// A leg as a URDF describes one: a base fixed to its parent, a revolute hip and a prismatic ankle, each at an origin
/// away from its parent bone.
SkeletonAsset leg() {
    SkeletonAsset skeleton;
    skeleton.bones = {{"base", none, Rigid::from(about(Vector::UnitZ(), 0.3), Vector(1.0, 0.0, 0.0)).unwrap()},
                      {"thigh", 0, Rigid::from(about(Vector::UnitX(), 0.2), Vector(0.0, 0.1, 0.0)).unwrap()},
                      {"foot", 1, Rigid::from(Rotation{}, Vector(0.0, 0.0, -0.3)).unwrap()}};
    skeleton.joints = {{"base_mount", JointType::Fixed},
                       {"hip", JointType::Revolute, Vector::UnitY()},
                       {"ankle", JointType::Prismatic, -Vector::UnitZ()}};
    return skeleton;
}

class ModelAssetsTest : public ::testing::Test {
protected:
    ModelAssetsTest() { world_.addDerivation<TransformHierarchy>(); }

    void SetUp() override {
        asset::AssetServiceConfig config;
        ASSERT_TRUE(render::material::addMaterialAssetProviders(config));
        ASSERT_TRUE(addSceneAssetProviders(config));
        config.mounts = {vernon_base_dir + "assets/builtin/"};
        auto initialized = asset::AssetService::init(std::move(config));
        ASSERT_TRUE(initialized) << initialized.unwrap_err();
    }
    void TearDown() override { asset::AssetService::destroy(); }

    /// `scene` inserted as the prefab `id`, its parts named under it.
    static PrefabAsset inserted(const ImportedScene &scene, const asset::AssetId &id = rig_id) {
        auto prefab = insertModel(scene, id);
        EXPECT_TRUE(prefab) << prefab.unwrap_err();
        return prefab ? *prefab.unwrap() : PrefabAsset{};
    }

    template <typename T> static void insertAsset(const std::string &id, T asset) {
        auto provider = asset::AssetService::provider<ArtifactAssetProvider<T>>();
        ASSERT_TRUE(provider) << provider.unwrap_err();
        auto added = provider.unwrap().get().insert(asset::AssetId(id), std::move(asset));
        ASSERT_TRUE(added) << added.unwrap_err();
    }

    SpawnedPrefab spawned(const PrefabAsset &prefab) {
        auto placed = spawn(world_, prefab);
        EXPECT_TRUE(placed) << placed.unwrap_err();
        return placed ? std::move(placed).unwrap() : SpawnedPrefab{};
    }

    Eigen::Matrix4d local(Entity entity) const {
        return utils::matrix(world_.get<ParentFromLocal>(entity)->get().transform);
    }
    Eigen::Matrix4d placement(Entity entity) const {
        return utils::matrix(world_.get<WorldFromLocal>(entity)->get().transform);
    }
    /// The entity drawing the renderer of `node` named `name`.
    Entity part(Entity node, const std::string &name) const {
        for (const Entity owned : world_.sources<world::OwnedBy>(node)) {
            if (world_.has<MeshRenderer>(owned) && world_.get<world::Name>(owned)->get().value == name) {
                return owned;
            }
        }
        return {};
    }

    world::World world_{world::WorldOptions{1}};
};

TEST_F(ModelAssetsTest, SplitTurnsJointsIntoASkeletonAndAttachesWhatTheyHeld) {
    auto split = splitScene(rig(), rig_id, {});
    ASSERT_TRUE(split) << split.unwrap_err();
    const ModelAssets &assets = split.unwrap();
    const PrefabAsset &prefab = assets.prefab;

    ASSERT_EQ(prefab.nodes.size(), 4U);
    EXPECT_EQ(prefab.nodes[0].name, "armature");
    EXPECT_TRUE(std::holds_alternative<std::monostate>(prefab.nodes[0].parent));
    EXPECT_EQ(prefab.nodes[1].name, "hand");
    EXPECT_EQ(prefab.nodes[2].name, "body");
    EXPECT_EQ(std::get<usize>(prefab.nodes[2].parent), 0U);
    EXPECT_EQ(prefab.nodes[3].name, "sword");
    for (const usize attached : {1U, 3U}) {
        const auto &bone = std::get<PrefabAsset::Bone>(prefab.nodes[attached].parent);
        EXPECT_EQ(bone.skeleton, 0U);
        EXPECT_EQ(bone.bone, "hand");
    }
    EXPECT_TRUE(utils::matrix(prefab.nodes[1].parent_from_local).isIdentity());

    ASSERT_EQ(assets.skeletons.size(), 1U);
    EXPECT_EQ(assets.skeletons[0].first.string(), "tests/rig/skeletons/hips");
    ASSERT_EQ(prefab.skeletons.size(), 1U);
    EXPECT_EQ(prefab.skeletons[0].skeleton.string(), "tests/rig/skeletons/hips");
    EXPECT_EQ(*prefab.skeletons[0].node, 0U);
    const SkeletonAsset &skeleton = assets.skeletons[0].second;
    ASSERT_EQ(skeleton.bones.size(), 2U);
    EXPECT_EQ(skeleton.bones[0].name, "hips");
    EXPECT_FALSE(skeleton.bones[0].parent);
    EXPECT_EQ(skeleton.bones[1].name, "hand");
    EXPECT_EQ(*skeleton.bones[1].parent, 0U);
    EXPECT_EQ(utils::matrix(skeleton.bones[1].parent_from_local),
              utils::matrix(rig().nodes[hand_node].parent_from_local));
    ASSERT_EQ(skeleton.joints.size(), 2U);
    for (usize index = 0; index < 2; ++index) {
        EXPECT_EQ(skeleton.joints[index].name, skeleton.bones[index].name);
        EXPECT_EQ(skeleton.joints[index].type, JointType::Affine);
    }

    ASSERT_EQ(assets.meshes.size(), 2U);
    EXPECT_EQ(assets.meshes[0].first.string(), "tests/rig/meshes/box");
    EXPECT_EQ(assets.meshes[1].first.string(), "tests/rig/meshes/skin");
    const MeshAsset &skin = assets.meshes[1].second;
    ASSERT_TRUE(skin.skin);
    EXPECT_EQ(skin.skin->bones, (std::vector<std::string>{"hips", "hand"}));
    EXPECT_EQ(*prefab.nodes[2].renderers.front().skeleton, 0U);

    ASSERT_EQ(assets.animations.size(), 1U);
    EXPECT_EQ(assets.animations[0].first.string(), "tests/rig/animations/wave");
    const AnimationAsset &wave = assets.animations[0].second;
    ASSERT_EQ(wave.channels.size(), 1U);
    EXPECT_EQ(wave.channels[0].joint, "hand");
}

TEST_F(ModelAssetsTest, SpawnedNodesAndBonesSitWhereTheSceneNodesDid) {
    const ImportedScene scene = rig();
    const PrefabAsset prefab = inserted(scene);
    const usize before = world_.size();
    const Entity anchor = spawnPart(world_, "anchor", {}, Rigid{});
    auto spawned_prefab = spawn(world_, prefab, anchor);
    ASSERT_TRUE(spawned_prefab) << spawned_prefab.unwrap_err();
    const SpawnedPrefab &placed = spawned_prefab.unwrap();
    ASSERT_EQ(placed.nodes.size(), 4U);
    ASSERT_EQ(placed.skeletons.size(), 1U);
    const Entity armature = placed.nodes[0];
    const std::vector<Entity> &joints = placed.skeletons[0].joints;
    const std::vector<Entity> &bones = placed.skeletons[0].bones;
    ASSERT_EQ(joints.size(), 2U);
    ASSERT_EQ(bones.size(), 2U);
    EXPECT_EQ(world_.get<world::OwnedBy>(armature)->get().owner, anchor);
    EXPECT_EQ(world_.get<ParentFromLocal>(joints[0])->get().parent, armature);
    EXPECT_EQ(world_.get<world::OwnedBy>(joints[0])->get().owner, armature);
    EXPECT_EQ(world_.get<ParentFromLocal>(bones[0])->get().parent, joints[0]);
    EXPECT_EQ(world_.get<ParentFromLocal>(joints[1])->get().parent, bones[0]);
    EXPECT_EQ(world_.get<world::Name>(bones[1])->get().value, "hand");

    EXPECT_TRUE(placement(bones[0]).isApprox(sceneFromLocal(scene, hips_node)));
    EXPECT_TRUE(placement(bones[1]).isApprox(sceneFromLocal(scene, hand_node)));
    EXPECT_TRUE(placement(placed.nodes[3]).isApprox(sceneFromLocal(scene, sword_node)));
    const Entity ring = part(placed.nodes[1], "ring");
    ASSERT_TRUE(ring.valid());
    EXPECT_TRUE(placement(ring).isApprox(sceneFromLocal(scene, hand_node)));

    const Entity body = part(placed.nodes[2], "body");
    ASSERT_TRUE(body.valid());
    EXPECT_TRUE(Mesh::cast(world_, world_.get<MeshRenderer>(body)->get().mesh));
    EXPECT_TRUE(placement(body).isApprox(sceneFromLocal(scene, body_node)));
    EXPECT_EQ(world_.get<Skin>(body)->get().joints, bones);
    EXPECT_EQ(world_.get<Skin>(body)->get().inverse_binds.size(), 2U);
    ASSERT_EQ(placed.clips.size(), 1U);
    EXPECT_EQ(placed.clips[0].name, "wave");

    ASSERT_TRUE(world_.destroy(anchor));
    for (const Entity entity : {armature, joints[0], joints[1], bones[0], bones[1], ring, body, placed.nodes[3]}) {
        EXPECT_FALSE(world_.alive(entity));
    }
    EXPECT_EQ(world_.size(), before);
}

TEST_F(ModelAssetsTest, AMeshBindsOnlyToASkeletonWithEveryBoneItNames) {
    inserted(rig());
    insertAsset("tests/stub/skeleton", skinSkeleton({{"hips", none, Rigid{}}, {"tail", 0, Rigid{}}}));
    PrefabAsset prefab;
    prefab.skeletons.push_back({asset::AssetId("tests/stub/skeleton"), none});
    PrefabAsset::Node body;
    body.name = "body";
    body.parent_from_local = Rigid{};
    body.renderers.push_back({"body", asset::AssetId("tests/rig/meshes/skin"), {}, 0});
    prefab.nodes.push_back(body);

    const usize before = world_.size();
    auto placed = spawn(world_, prefab);
    ASSERT_FALSE(placed);
    EXPECT_NE(placed.unwrap_err().find("tests/stub/skeleton, which lacks its bones 'hand'"), std::string::npos)
        << placed.unwrap_err();
    EXPECT_EQ(world_.size(), before);
}

TEST_F(ModelAssetsTest, OneMeshIsPosedByEitherOfTwoSkeletons) {
    inserted(rig());
    const Rigid up = Rigid::from(Rotation{}, Vector(0.0, 1.0, 0.0)).unwrap();
    insertAsset("tests/tall/skeleton", skinSkeleton({{"hips", none, up}, {"hand", 0, up}, {"head", 0, up}}));
    PrefabAsset prefab;
    prefab.skeletons.push_back({asset::AssetId("tests/rig/skeletons/hips"), none});
    prefab.skeletons.push_back({asset::AssetId("tests/tall/skeleton"), none});
    PrefabAsset::Node bodies;
    bodies.name = "bodies";
    bodies.parent_from_local = Rigid{};
    for (const usize skeleton : {0U, 1U}) {
        bodies.renderers.push_back(
            {"body " + std::to_string(skeleton), asset::AssetId("tests/rig/meshes/skin"), {}, skeleton});
    }
    prefab.nodes.push_back(bodies);

    const SpawnedPrefab placed = spawned(prefab);
    ASSERT_EQ(placed.skeletons.size(), 2U);
    const std::vector<Entity> &tall = placed.skeletons[1].bones;
    EXPECT_EQ(world_.get<Skin>(part(placed.nodes[0], "body 0"))->get().joints, placed.skeletons[0].bones);
    EXPECT_EQ(world_.get<Skin>(part(placed.nodes[0], "body 1"))->get().joints, (std::vector<Entity>{tall[0], tall[1]}));
}

TEST_F(ModelAssetsTest, SplitRejectsASkinWithJointsOutsideOneSkeleton) {
    ImportedScene scene = rig();
    scene.skins[0].joints.push_back(sword_node);
    scene.skins[0].inverse_binds.emplace_back(Eigen::Matrix4d::Identity());
    auto split = splitScene(scene, rig_id, {});
    ASSERT_FALSE(split);
    EXPECT_NE(split.unwrap_err().find("outside one skeleton, such as 'sword'"), std::string::npos)
        << split.unwrap_err();
}

TEST_F(ModelAssetsTest, RenderersOverrideOnlySlotsTheirMeshDrawsOtherwiseAndARecordCanReplaceAll) {
    ImportedScene scene;
    scene.meshes.push_back({"box", buildGeometry(geometry::boxMesh()).expect("a box builds")});
    for (const Eigen::Vector4f &color : {Eigen::Vector4f(1, 0, 0, 1), Eigen::Vector4f(0, 0, 1, 1)}) {
        ImportedMaterial material;
        material.name = "painted";
        material.desc.base_color = color;
        scene.materials.push_back(std::move(material));
    }
    for (const usize material : {0U, 0U, 1U}) {
        scene.nodes.push_back(node("box", none, Rigid{}));
        scene.nodes.back().renderers.push_back(renderer("box", 0));
        scene.nodes.back().renderers.back().materials[0] = material;
    }
    const PrefabAsset prefab = inserted(scene, asset::AssetId("tests/boxes"));
    ASSERT_EQ(prefab.nodes.size(), 3U);
    EXPECT_TRUE(prefab.nodes[0].renderers[0].materials.empty());
    EXPECT_TRUE(prefab.nodes[1].renderers[0].materials.empty());
    ASSERT_EQ(prefab.nodes[2].renderers[0].materials.size(), 1U);

    auto resources = spawnResources(world_, prefab, {});
    ASSERT_TRUE(resources) << resources.unwrap_err();
    EXPECT_EQ(resources.unwrap().meshes.size(), 1U);
    EXPECT_EQ(resources.unwrap().materials.size(), 2U);
    const SpawnedPrefab placed = [&] {
        auto spawned_prefab = spawn(world_, prefab, resources.unwrap());
        EXPECT_TRUE(spawned_prefab) << spawned_prefab.unwrap_err();
        return spawned_prefab ? std::move(spawned_prefab).unwrap() : SpawnedPrefab{};
    }();
    ASSERT_EQ(placed.nodes.size(), 3U);
    const auto drawnWith = [&](usize index) {
        return world_.get<MeshRenderer>(part(placed.nodes[index], "box"))->get().materials.at(0);
    };
    EXPECT_EQ(drawnWith(0), drawnWith(1));
    EXPECT_NE(drawnWith(0), drawnWith(2));

    const Entity grey = Material::spawn(world_, "grey", {}, Material::cast(world_, drawnWith(0)).unwrap().instance())
                            .expect("a material record spawns")
                            .entity();
    auto replaced = spawnResources(world_, prefab, {}, grey);
    ASSERT_TRUE(replaced) << replaced.unwrap_err();
    EXPECT_TRUE(replaced.unwrap().materials.empty());
    auto all_grey = spawn(world_, prefab, replaced.unwrap());
    ASSERT_TRUE(all_grey) << all_grey.unwrap_err();
    for (const Entity box : all_grey.unwrap().nodes) {
        const MeshRenderer &drawing = world_.get<MeshRenderer>(part(box, "box"))->get();
        ASSERT_FALSE(drawing.materials.empty());
        for (const auto &[slot, material] : drawing.materials) {
            EXPECT_EQ(material, grey) << "slot " << slot;
        }
    }
}

TEST_F(ModelAssetsTest, DerivingANodesMaterialsRecolorsOnlyItAndSharesTheRest) {
    ImportedScene scene;
    scene.meshes.push_back({"box", buildGeometry(geometry::boxMesh()).expect("a box builds")});
    for (const Eigen::Vector4f &color : {Eigen::Vector4f(0.5F, 0.3F, 0.2F, 1), Eigen::Vector4f(0.4F, 0.8F, 0.2F, 1)}) {
        ImportedMaterial material;
        material.desc.base_color = color;
        scene.materials.push_back(std::move(material));
    }
    for (const auto &[name, material] : {std::pair<const char *, usize>{"trunk", 0}, {"leaves", 1}}) {
        scene.nodes.push_back(node(name, none, Rigid{}));
        scene.nodes.back().renderers.push_back(renderer("box", 0));
        scene.nodes.back().renderers.back().materials[0] = material;
    }
    const PrefabAsset prefab = inserted(scene, asset::AssetId("tests/tree"));
    const SpawnedResources resources = spawnResources(world_, prefab, {}).expect("the records spawn");
    const nlohmann::json red = {{"params", {{"base_color", {1.0, 0.0, 0.0, 1.0}}}}};

    auto derived = deriveMaterials(world_, prefab, resources, "leaves", red, {});
    ASSERT_TRUE(derived) << derived.unwrap_err();
    EXPECT_EQ(derived.unwrap().meshes, resources.meshes);
    const SpawnedPrefab plain = spawn(world_, prefab, resources).expect("the plain tree spawns");
    const SpawnedPrefab tinted = spawn(world_, prefab, derived.unwrap()).expect("the tinted tree spawns");
    const auto drawnWith = [&](const SpawnedPrefab &placed, usize index) {
        return world_.get<MeshRenderer>(part(placed.nodes[index], "box"))->get().materials.at(0);
    };
    EXPECT_EQ(drawnWith(tinted, 0), drawnWith(plain, 0));
    EXPECT_NE(drawnWith(tinted, 1), drawnWith(plain, 1));
    const auto baseColor = [&](Entity record) {
        return Material::cast(world_, record).unwrap().instance()->parameters().at("params").at("base_color");
    };
    EXPECT_EQ(baseColor(drawnWith(tinted, 1)), red["params"]["base_color"]);
    EXPECT_FLOAT_EQ(baseColor(drawnWith(plain, 1))[1].get<f32>(), 0.8F);

    auto unnamed = deriveMaterials(world_, prefab, resources, "crown", red, {});
    ASSERT_FALSE(unnamed);
    EXPECT_NE(unnamed.unwrap_err().find("no node named 'crown'"), std::string::npos) << unnamed.unwrap_err();
}

TEST_F(ModelAssetsTest, SkeletonsRejectJointsNotUnderTheirParentJoint) {
    const Entity a = spawnPart(world_, "a", {}, Rigid{});
    const Entity b = spawnPart(world_, "b", {}, Rigid{});
    Skeleton skeleton;
    EXPECT_FALSE(skeleton.build(world_, {{"a", a, none}, {"b", b, 0}}));
}

TEST_F(ModelAssetsTest, SolvingWithoutEffectorsLeavesEveryJointWhereItIs) {
    const SpawnedPrefab placed = spawned(inserted(rig()));
    ASSERT_EQ(placed.skeletons.size(), 1U);
    const Entity hips = placed.skeletons[0].bones[0];
    const Entity hand = placed.skeletons[0].bones[1];
    const Eigen::Matrix4d hips_local = local(hips);
    const Eigen::Matrix4d hand_local = local(hand);
    const Eigen::Matrix4d hand_world = placement(hand);

    EXPECT_TRUE(placed.skeletons[0].skeleton->solveIK(world_, {}, {}));
    EXPECT_TRUE(local(hips).isApprox(hips_local, 1e-9)) << local(hips);
    EXPECT_TRUE(local(hand).isApprox(hand_local, 1e-9)) << local(hand);
    EXPECT_TRUE(placement(hand).isApprox(hand_world, 1e-9)) << placement(hand);
}

TEST_F(ModelAssetsTest, JointsSpawnAtTheirOriginsWithTheirBonesWhereTheRestPosePutsThem) {
    const Entity anchor = spawnPart(world_, "anchor", {}, Rigid::from(Rotation{}, Vector(0.0, 0.0, 2.0)).unwrap());
    const SkeletonAsset skeleton = leg();
    auto spawned_skeleton = spawnSkeleton(world_, skeleton, anchor);
    ASSERT_TRUE(spawned_skeleton) << spawned_skeleton.unwrap_err();
    const SpawnedSkeleton &placed = spawned_skeleton.unwrap();
    ASSERT_EQ(placed.joints.size(), 3U);
    Eigen::Matrix4d rest = placement(anchor);
    for (usize index = 0; index < 3; ++index) {
        SCOPED_TRACE(skeleton.bones[index].name);
        EXPECT_EQ(world_.get<world::Name>(placed.joints[index])->get().value, skeleton.joints[index].name);
        EXPECT_TRUE(local(placed.joints[index]).isApprox(utils::matrix(skeleton.bones[index].parent_from_local)));
        EXPECT_TRUE(local(placed.bones[index]).isIdentity());
        rest = rest * utils::matrix(skeleton.bones[index].parent_from_local);
        EXPECT_TRUE(placement(placed.bones[index]).isApprox(rest, 1e-12));
    }
    EXPECT_GE(placed.skeleton->getJointId("hip"), 0);
    EXPECT_EQ(placed.skeleton->getJointId("thigh"), -1);
}

TEST_F(ModelAssetsTest, SolvingWithoutEffectorsLeavesBonesBehindJointOriginsWhereTheyAre) {
    auto spawned_skeleton = spawnSkeleton(world_, leg());
    ASSERT_TRUE(spawned_skeleton) << spawned_skeleton.unwrap_err();
    const SpawnedSkeleton &placed = spawned_skeleton.unwrap();
    std::vector<Eigen::Matrix4d> before;
    for (const Entity bone : placed.bones) {
        before.push_back(placement(bone));
    }
    EXPECT_TRUE(placed.skeleton->solveIK(world_, {}, {}));
    for (usize index = 0; index < placed.bones.size(); ++index) {
        EXPECT_TRUE(local(placed.bones[index]).isIdentity(1e-9)) << local(placed.bones[index]);
        EXPECT_TRUE(placement(placed.bones[index]).isApprox(before[index], 1e-9)) << index;
    }
}

TEST_F(ModelAssetsTest, SkeletonsNeedANamedJointMovingEachBone) {
    SkeletonAsset missing = leg();
    missing.joints.pop_back();
    SkeletonAsset shared = leg();
    shared.joints[2].name = "hip";
    SkeletonAsset tilted = leg();
    tilted.joints[1].axis = Vector(1.0, 1.0, 0.0);
    SkeletonAsset ranged = leg();
    ranged.joints[0].range = physics::Interval{0.0, 1.0};
    SkeletonAsset pushing = leg();
    pushing.joints[1].damping = -1.0;
    for (const auto &[skeleton, message] :
         std::vector<std::pair<SkeletonAsset, std::string>>{{missing, "3 bones but 2 joints"},
                                                            {shared, "another joint's: 'hip'"},
                                                            {tilted, "no unit axis"},
                                                            {ranged, "is not revolute or prismatic"},
                                                            {pushing, "negative"}}) {
        auto valid = skeleton.validate();
        ASSERT_FALSE(valid) << message;
        EXPECT_NE(valid.unwrap_err().find(message), std::string::npos) << valid.unwrap_err();
    }
    EXPECT_TRUE(leg().validate());
}

TEST_F(ModelAssetsTest, AnimationsKeepTheChannelsTheyDoNotAnimate) {
    SpawnedPrefab placed = spawned(inserted(rig()));
    ASSERT_EQ(placed.skeletons.size(), 1U);
    ASSERT_EQ(placed.clips.size(), 1U);
    const Entity hand = placed.skeletons[0].bones[1];

    SkinAnimationSystem animation(world_);
    animation.setSkeleton(placed.kinematicSkeletons());
    animation.setAnimationClips(std::move(placed.clips));
    animation.evaluateSkin(world_, 0.0F);

    const Eigen::Quaterniond turn(Eigen::AngleAxisd(1.0, Vector::UnitX()));
    const VectorScale expected = VectorScale::from(Rotation::from(turn.toRotationMatrix()).unwrap(),
                                                   Vector::Constant(3.0), Vector(0.0, 50.0, 0.0))
                                     .unwrap();
    EXPECT_TRUE(local(hand).isApprox(expected.matrix(), 1e-6)) << local(hand);
}

TEST(AppendPrefabTest, PartsKeepWhatTheyAreAttachedToAndTheirRootsMoveUnderTheNode) {
    const asset::AssetId mesh("meshes/cube");
    PrefabAsset prefab;
    prefab.nodes = {{"root", std::monostate{}, Rigid{}, {}}, {"holder", usize{0}, Rigid{}, {}}};
    prefab.skeletons = {{asset::AssetId("skeletons/arm"), usize{0}}};
    PrefabAsset part;
    part.nodes = {{"top", std::monostate{}, Rigid{}, {}},
                  {"child", usize{0}, Rigid{}, {{"drawn", mesh, {}, usize{0}}}},
                  {"on_bone", PrefabAsset::Bone{0, "hand"}, Rigid{}, {}}};
    part.skeletons = {{asset::AssetId("skeletons/hand"), none}};
    part.animations = {asset::AssetId("animations/wave")};
    part.collisions = {{"grip", PrefabAsset::Bone{0, "hand"}, asset::AssetId("colliders/grip")},
                       {"lid", usize{1}, asset::AssetId("colliders/lid")}};
    part.bodies = {{usize{1}, asset::AssetId("bodies/lid")}};
    part.actuators = {{"wrist", 0, "wrist", asset::AssetId("motors/wrist"), 1.0, none}};

    appendPrefab(prefab, part, usize{1});
    ASSERT_EQ(prefab.nodes.size(), 5U);
    EXPECT_EQ(std::get<usize>(prefab.nodes[2].parent), 1U);
    EXPECT_EQ(std::get<usize>(prefab.nodes[3].parent), 2U);
    EXPECT_EQ(prefab.nodes[3].renderers[0].skeleton.value_or(0), 1U);
    EXPECT_EQ(std::get<PrefabAsset::Bone>(prefab.nodes[4].parent).skeleton, 1U);
    ASSERT_EQ(prefab.skeletons.size(), 2U);
    EXPECT_EQ(prefab.skeletons[1].node.value_or(0), 1U);
    EXPECT_EQ(prefab.animations.size(), 1U);
    EXPECT_EQ(std::get<PrefabAsset::Bone>(prefab.collisions[0].at).skeleton, 1U);
    EXPECT_EQ(std::get<usize>(prefab.collisions[1].at), 3U);
    EXPECT_EQ(std::get<usize>(prefab.bodies[0].at), 3U);
    EXPECT_EQ(prefab.actuators[0].skeleton, 1U);
    auto valid = prefab.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();

    // Appended under the prefab's parent, the part's roots stay roots.
    PrefabAsset loose;
    appendPrefab(loose, part, none);
    EXPECT_TRUE(std::holds_alternative<std::monostate>(loose.nodes[0].parent));
    EXPECT_FALSE(loose.skeletons[0].node);
}

TEST_F(ModelAssetsTest, ResolversFindNoJointForAnUnknownName) {
    const SpawnedPrefab placed = spawned(inserted(rig()));
    ASSERT_EQ(placed.skeletons.size(), 1U);
    const Skeleton &skeleton = *placed.skeletons[0].skeleton;
    JointNameResolver resolver;
    resolver.addPrefixStrip("rig:");
    EXPECT_EQ(resolver.resolve("hand", skeleton), skeleton.getJointId("hand"));
    EXPECT_EQ(resolver.resolve("rig:hand", skeleton), skeleton.getJointId("hand"));
    EXPECT_EQ(resolver.resolve("tail", skeleton), -1);
}

} // namespace
} // namespace vernon

#include "animation/skin_animation_system.h"
#include "geometry/surface_mesh/shapes.h"
#include "physics_engine/jacobian_ik_qp.h"
#include "scene/imported_scene.h"
#include "scene/mesh_build.h"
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

class ImportedSceneTest : public ::testing::Test {
protected:
    ImportedSceneTest() { world_.addView<TransformHierarchy>(); }

    SpawnedScene spawnScene(const ImportedScene &scene) {
        auto spawned = spawn(world_, scene);
        EXPECT_TRUE(spawned) << spawned.unwrap_err();
        return spawned ? std::move(spawned).unwrap() : SpawnedScene{};
    }

    Eigen::Matrix4d local(Entity entity) const {
        return utils::matrix(world_.get<ParentFromLocal>(entity)->get().transform);
    }
    Eigen::Matrix4d placement(Entity entity) const {
        return utils::matrix(world_.get<WorldFromLocal>(entity)->get().transform);
    }

    /// An armature scaled to centimeters, with a hips joint and a hand joint under it.
    static ImportedScene rig() {
        ImportedScene scene;
        scene.nodes.push_back(node(
            "armature", none,
            VectorScale::from(about(Vector::UnitX(), 0.4), Vector::Constant(0.01), Vector(0.0, 0.0, 1.0)).unwrap()));
        scene.nodes.push_back(node(
            "hips", 0,
            VectorScale::from(about(Vector::UnitY(), 0.5), Vector(1.0, 2.0, 1.0), Vector(0.0, 100.0, 0.0)).unwrap()));
        scene.nodes.push_back(node(
            "hand", 1,
            VectorScale::from(about(Vector::UnitZ(), 0.2), Vector::Constant(3.0), Vector(0.0, 50.0, 0.0)).unwrap()));
        ImportedSkeleton skeleton;
        skeleton.joints.push_back({1, none});
        skeleton.joints.push_back({2, 0});
        scene.skeletons.push_back(std::move(skeleton));
        return scene;
    }

    world::World world_{world::WorldOptions{1}};
};

TEST_F(ImportedSceneTest, SpawnPlacesNodesInTheirParentsAndRenderersAtTheirNodes) {
    ImportedScene scene;
    scene.nodes.push_back(node("root", none, Rigid::from(about(Vector::UnitZ(), 0.3), Vector(1.0, 0.0, 0.0)).unwrap()));
    scene.nodes.push_back(
        node("child", 0, VectorScale::from({}, Vector::Constant(2.0), Vector(0.0, 1.0, 0.0)).unwrap()));
    scene.meshes.push_back({"plane", buildGeometry(geometry::planeMesh(1.0F, 1.0F)).unwrap()});
    ImportedRenderer renderer;
    renderer.name = "skinned";
    renderer.mesh = 0;
    renderer.skin = 0;
    scene.nodes[1].renderers.push_back(renderer);
    scene.skins.push_back({{0, 1}, {Eigen::Matrix4d::Identity()}});

    const SpawnedScene spawned = spawnScene(scene);
    ASSERT_EQ(spawned.nodes.size(), 2U);
    const Entity root = spawned.nodes[0];
    const Entity child = spawned.nodes[1];
    EXPECT_EQ(world_.get<world::Name>(root)->get().value, "root");
    EXPECT_EQ(world_.get<world::Name>(child)->get().value, "child");
    EXPECT_FALSE(world_.has<world::OwnedBy>(root));
    EXPECT_FALSE(world_.get<ParentFromLocal>(root)->get().parent.valid());
    ASSERT_TRUE(world_.has<world::OwnedBy>(child));
    EXPECT_EQ(world_.get<world::OwnedBy>(child)->get().owner, root);
    EXPECT_EQ(world_.get<ParentFromLocal>(child)->get().parent, root);

    const std::vector<Entity> &parts = world_.sources<world::OwnedBy>(child);
    ASSERT_EQ(parts.size(), 1U);
    const Entity drawn = parts.front();
    EXPECT_EQ(world_.get<world::Name>(drawn)->get().value, "skinned");
    ASSERT_TRUE(world_.has<MeshRenderer>(drawn));
    EXPECT_TRUE(Mesh::cast(world_, world_.get<MeshRenderer>(drawn)->get().mesh));
    EXPECT_EQ(world_.get<ParentFromLocal>(drawn)->get().parent, child);
    EXPECT_TRUE(placement(drawn).isApprox(utils::matrix(scene.rootFromLocal(1))));
    const Skin &skin = world_.get<Skin>(drawn)->get();
    EXPECT_EQ(skin.joints, (std::vector<Entity>{root, child}));
    EXPECT_EQ(skin.inverse_binds.size(), 1U);

    ASSERT_TRUE(world_.destroy(root));
    EXPECT_FALSE(world_.alive(child));
    EXPECT_FALSE(world_.alive(drawn));
}

TEST_F(ImportedSceneTest, SkeletonsRejectJointsOutsideTheirParentJointsSpace) {
    ImportedScene scene;
    scene.nodes.push_back(node("a", none, Rigid{}));
    scene.nodes.push_back(node("b", none, Rigid{}));
    const SpawnedScene spawned = spawnScene(scene);
    Skeleton skeleton;
    EXPECT_FALSE(skeleton.build(world_, {{"a", spawned.nodes[0], none}, {"b", spawned.nodes[1], 0}}));
}

TEST_F(ImportedSceneTest, SolvingWithoutEffectorsLeavesEveryJointWhereItIs) {
    const SpawnedScene spawned = spawnScene(rig());
    ASSERT_EQ(spawned.skeletons.size(), 1U);
    const Entity hips = spawned.nodes[1];
    const Entity hand = spawned.nodes[2];
    const Eigen::Matrix4d hips_local = local(hips);
    const Eigen::Matrix4d hand_local = local(hand);
    const Eigen::Matrix4d hand_world = placement(hand);

    EXPECT_TRUE(spawned.skeletons[0]->solveIK(world_, {}, {}));
    EXPECT_TRUE(local(hips).isApprox(hips_local, 1e-9)) << local(hips);
    EXPECT_TRUE(local(hand).isApprox(hand_local, 1e-9)) << local(hand);
    EXPECT_TRUE(placement(hand).isApprox(hand_world, 1e-9)) << placement(hand);
}

TEST_F(ImportedSceneTest, ClipsKeepTheChannelsTheyDoNotAnimate) {
    SpawnedScene spawned = spawnScene(rig());
    ASSERT_EQ(spawned.skeletons.size(), 1U);
    const Entity hand = spawned.nodes[2];
    const Eigen::Quaterniond turn(Eigen::AngleAxisd(1.0, Vector::UnitX()));
    KeyFrame key_frame;
    key_frame.channel = TransformChannel::Rotation;
    key_frame.joint_index[0] = spawned.skeletons[0]->getJointId("hand");
    key_frame.timeStamp = {0.0F};
    key_frame.transform = {Eigen::Vector4f(static_cast<f32>(turn.x()), static_cast<f32>(turn.y()),
                                           static_cast<f32>(turn.z()), static_cast<f32>(turn.w()))};

    SkinAnimationSystem animation(world_);
    animation.setSkeleton(spawned.skeletons);
    animation.setAnimationClips({AnimationClip{"turn", {key_frame}}});
    animation.update();

    const VectorScale expected = VectorScale::from(Rotation::from(turn.toRotationMatrix()).unwrap(),
                                                   Vector::Constant(3.0), Vector(0.0, 50.0, 0.0))
                                     .unwrap();
    EXPECT_TRUE(local(hand).isApprox(expected.matrix(), 1e-6)) << local(hand);
}

TEST_F(ImportedSceneTest, ResolversFindNoJointForAnUnknownName) {
    const SpawnedScene spawned = spawnScene(rig());
    ASSERT_EQ(spawned.skeletons.size(), 1U);
    const Skeleton &skeleton = *spawned.skeletons[0];
    JointNameResolver resolver;
    resolver.addPrefixStrip("rig:");
    EXPECT_EQ(resolver.resolve("hand", skeleton), skeleton.getJointId("hand"));
    EXPECT_EQ(resolver.resolve("rig:hand", skeleton), skeleton.getJointId("hand"));
    EXPECT_EQ(resolver.resolve("tail", skeleton), -1);
}

} // namespace
} // namespace vernon

#include "api/animator.h"
#include "api/prefab_instance.h"
#include "api/scene_file.h"
#include "env.h"
#include "physics_engine/physics_assets.h"
#include "render/material/asset/material_provider.h"
#include "scene/model_asset_providers.h"
#include "scene/transform_hierarchy.h"
#include "utils/typed_transform.hpp"

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

namespace vernon::api {
namespace {

const std::string human = vernon_base_dir + "assets/third_party/models/gltf/quaternius_ual/animation_library.glb";

/// A world holding an instance of the human, whose model has its walking and idling clips.
class AnimatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        asset::AssetServiceConfig config;
        ASSERT_TRUE(render::material::addMaterialAssetProviders(config));
        ASSERT_TRUE(addSceneAssetProviders(config));
        ASSERT_TRUE(physics::addPhysicsAssetProviders(config));
        config.mounts = {vernon_base_dir + "assets/builtin/"};
        auto initialized = asset::AssetService::init(std::move(config));
        ASSERT_TRUE(initialized) << initialized.unwrap_err();
        world_ = newWorld();
        auto spawned = spawnFileInstance(*world_, human, world::Entity{});
        ASSERT_TRUE(spawned) << spawned.unwrap_err();
        instance_ = spawned.unwrap();
    }
    void TearDown() override {
        world_.reset();
        asset::AssetService::destroy();
    }

    static std::unique_ptr<world::World> newWorld() {
        auto world = std::make_unique<world::World>();
        world->addDerivation<TransformHierarchy>();
        return world;
    }

    /// The local transform of every joint of the instance's skeletons.
    static std::vector<Eigen::Matrix4d> pose(const world::World &world, world::Entity instance) {
        std::vector<Eigen::Matrix4d> pose;
        for (const auto &skeleton : world.get<PrefabSkeletons>(instance)->get().skeletons) {
            for (int joint = 1; joint <= skeleton->jointCount(); ++joint) {
                pose.push_back(utils::matrix(world.get<ParentFromLocal>(skeleton->getJoint(joint))->get().transform));
            }
        }
        return pose;
    }

    static bool samePose(const std::vector<Eigen::Matrix4d> &a, const std::vector<Eigen::Matrix4d> &b) {
        for (usize joint = 0; joint < a.size(); ++joint) {
            if (!a[joint].isApprox(b[joint], 1e-9)) {
                return false;
            }
        }
        return a.size() == b.size();
    }

    std::unique_ptr<world::World> world_;
    world::Entity instance_;
};

TEST_F(AnimatorTest, AClipPosesTheInstancesSkeletonsAsItsClockAdvances) {
    ASSERT_FALSE(world_->get<PrefabSkeletons>(instance_)->get().skeletons.empty());
    auto made = Animator::create(*world_, instance_);
    ASSERT_TRUE(made) << made.unwrap_err();
    Animator &animator = *made.unwrap();
    auto walk = animator.clipDuration("Walk_Loop");
    ASSERT_TRUE(walk) << walk.unwrap_err();
    EXPECT_GT(walk.unwrap(), 0.0);

    ASSERT_TRUE(animator.play("Walk_Loop", true));
    const std::vector<Eigen::Matrix4d> start = pose(*world_, instance_);
    ASSERT_TRUE(animator.update(walk.unwrap() / 2));
    const std::vector<Eigen::Matrix4d> stride = pose(*world_, instance_);
    EXPECT_FALSE(samePose(start, stride)) << "half a stride moves the legs";
    ASSERT_TRUE(animator.update(walk.unwrap() / 2));
    EXPECT_TRUE(samePose(start, pose(*world_, instance_))) << "a looping clip returns to its start";

    EXPECT_FALSE(animator.play("Moonwalk", true));
    EXPECT_FALSE(animator.clipDuration("Moonwalk"));
}

TEST_F(AnimatorTest, ALoadedInstanceAnimatesAndARespawnedOneNoLonger) {
    auto text = saveScene(*world_);
    ASSERT_TRUE(text) << text.unwrap_err();
    std::unique_ptr<world::World> loaded = newWorld();
    auto read = loadScene(*loaded, text.unwrap());
    ASSERT_TRUE(read) << read.unwrap_err();
    const world::Entity instance = *loaded->find(*world_->id(instance_));
    auto made = Animator::create(*loaded, instance);
    ASSERT_TRUE(made) << made.unwrap_err();
    ASSERT_TRUE(made.unwrap()->play("Idle_Loop", true));

    ASSERT_TRUE(loaded->set(instance, PrefabSkeletons{}));
    EXPECT_FALSE(made.unwrap()->update(0.1)) << "the skeletons it posed were replaced";
    ASSERT_TRUE(loaded->destroy(instance));
    EXPECT_FALSE(made.unwrap()->play("Idle_Loop", true));
}

TEST_F(AnimatorTest, AnEntityWithoutSpawnedPartsHasNoAnimator) {
    EXPECT_FALSE(Animator::create(*world_, world_->create()));
    const world::Entity unspawned = world_->create();
    ASSERT_TRUE(world_->set(unspawned, PrefabInstance{{}, human, false}));
    EXPECT_FALSE(Animator::create(*world_, unspawned));
}

} // namespace
} // namespace vernon::api

#ifndef VERNON_RENDER_TESTS_GLTF_SCENE_H
#define VERNON_RENDER_TESTS_GLTF_SCENE_H

#include "animation/skeleton.h"
#include "animation/skin_animation_system.h"
#include "asset/asset_service.h"
#include "model/model.h"
#include "model/model_asset_providers.h"
#include "physics/kinematics/jacobian_ik.h"
#include "world/transform_hierarchy.h"

#include <gtest/gtest.h>

#include <string>

namespace vernon::render::testing {

/// Spawns the file into `world`; its skeletons and clips go to `animation`.
inline void loadGLTF(world::World &world, SkinAnimationSystem &animation, const std::string &path) {
    auto prefab = importModel(path);
    ASSERT_TRUE(prefab) << prefab.unwrap_err();
    auto spawned = spawn(world, *prefab.unwrap());
    ASSERT_TRUE(spawned) << spawned.unwrap_err();
    SpawnedPrefab scene = std::move(spawned).unwrap();
    if (!scene.skeletons.empty()) {
        animation.setSkeleton(scene.kinematicSkeletons());
        if (!scene.clips.empty()) {
            animation.setAnimationClips(std::move(scene.clips));
        }
    }
}

/// Adds the file's animations to the skeletons `animation` already plays; its meshes are not spawned.
inline void loadAnimationOnly(SkinAnimationSystem &animation, const std::string &path) {
    auto prefab = importModel(path);
    ASSERT_TRUE(prefab) << prefab.unwrap_err();
    std::vector<AnimationClip> clips;
    for (const asset::AssetId &id : prefab.unwrap()->animations) {
        auto clip = asset::AssetService::load<AnimationAsset>(id);
        ASSERT_TRUE(clip) << clip.unwrap_err();
        clips.push_back(bindAnimation(*clip.unwrap(), animation.getSkeletons()));
    }
    animation.addAnimationClips(std::move(clips));
}

/// Pulls the mannequin's right hand 1 cm toward +z each frame after the animation poses it.
class IKSystem : public world::System<IKSystem, world::Reads<const WorldFromLocal>, world::Writes<ParentFromLocal>> {
public:
    using After = world::After<SkinAnimationSystem>;

    IKSystem(world::World &, Skeleton *skeleton) : skeleton_(skeleton) {}

    Result<Unit, std::string> run(const Context &world, const world::Clock &) {
        const int hand_id = skeleton_->getJointId("characters3d.com___R_Hand");
        const world::Entity hand = skeleton_->getJoint(hand_id);
        if (!hand.valid()) {
            return Err(std::string("the mannequin has no right hand"));
        }
        const auto position = [&] {
            return Eigen::Vector3d(utils::matrix(world.get<WorldFromLocal>(hand)->get().transform).block<3, 1>(0, 3));
        };

        const Eigen::Vector3d initial = position();
        // Same as current animated pose: IK should converge immediately and hold the walk cycle.
        const Eigen::Vector3d target = initial + Eigen::Vector3d(0.0, 0.0, 0.01);

        physics::JacobianIkEffector eff;
        eff.id = hand_id;
        eff.target = physics::EffectorTarget::Joint;
        eff.target_world = target;

        physics::JacobianIkQPOptions opt;
        opt.max_iterations = 100;
        opt.step_scale = 0.7;
        opt.default_damping_squared = 1e-4;
        opt.position_tolerance = 1e-2;
        skeleton_->solveIK(world, {eff}, opt);
        EXPECT_LT((position() - target).norm(), 1.5e-2);
        return Ok(unit);
    }

private:
    Skeleton *skeleton_{nullptr};
};

} // namespace vernon::render::testing

#endif

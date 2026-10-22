#ifndef VERNON_RENDER_TESTS_GLTF_SCENE_H
#define VERNON_RENDER_TESTS_GLTF_SCENE_H

#include "animation/skeleton.h"
#include "animation/skin_animation_system.h"
#include "arch/ecs/system.h"
#include "physics_engine/jacobian_ik_qp.h"
#include "scene/gltf_adaptor.h"
#include "scene/transform_hierarchy.h"

#include <gtest/gtest.h>

#include <string>

namespace vernon::render::testing {

/// Spawns the file into `world`; its skeletons and clips go to `animation`.
inline void loadGLTF(world::World &world, SkinAnimationSystem &animation, const std::string &path) {
    GLTFParser parser(path);
    auto imported = GLTFImporter(parser.data()).import();
    ASSERT_TRUE(imported) << imported.unwrap_err();
    auto spawned = spawn(world, imported.unwrap());
    ASSERT_TRUE(spawned) << spawned.unwrap_err();
    SpawnedScene scene = std::move(spawned).unwrap();
    if (!scene.skeletons.empty()) {
        animation.setSkeleton(std::move(scene.skeletons));
        if (!scene.clips.empty()) {
            animation.setAnimationClips(std::move(scene.clips));
        }
    }
}

/// Adds the file's animations to the skeletons `animation` already plays; its meshes are discarded.
inline void loadAnimationOnly(SkinAnimationSystem &animation, const std::string &path) {
    GLTFParser parser(path);
    auto imported = GLTFImporter(parser.data()).import();
    ASSERT_TRUE(imported) << imported.unwrap_err();
    animation.addAnimationClips(bindClips(imported.unwrap(), animation.getSkeletons()));
}

/// Pulls the mannequin's right hand 1 cm toward +z each frame after the animation poses it.
class IKSystem : public SystemBase {
public:
    IKSystem(world::World &world, Skeleton *skeleton) : world_(world), skeleton_(skeleton) {}

    void update() override {
        const int hand_id = skeleton_->getJointId("characters3d.com___R_Hand");
        ASSERT_GE(hand_id, 0);

        const world::Entity hand = skeleton_->getJoint(hand_id);
        ASSERT_TRUE(hand.valid());
        const auto position = [&] {
            return Eigen::Vector3d(utils::matrix(world_.get<WorldFromLocal>(hand)->get().transform).block<3, 1>(0, 3));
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
        skeleton_->solveIK(world_, {eff}, opt);
        EXPECT_LT((position() - target).norm(), 1.5e-2);
    }

private:
    world::World &world_;
    Skeleton *skeleton_{nullptr};
};

} // namespace vernon::render::testing

#endif

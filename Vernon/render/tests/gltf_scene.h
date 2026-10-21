#ifndef VERNON_RENDER_TESTS_GLTF_SCENE_H
#define VERNON_RENDER_TESTS_GLTF_SCENE_H

#include "animation/skeleton.h"
#include "animation/skin_animation_system.h"
#include "arch/ecs/system.h"
#include "physics_engine/jacobian_ik_qp.h"
#include "scene/gltf_adaptor.h"
#include "scene/scene.h"

#include <gtest/gtest.h>

#include <string>

namespace vernon::render::testing {

inline void loadGLTF(Scene &scene, SkinAnimationSystem *animation, const std::string &path) {
    GLTFParser parser(path);
    GLTFSceneAdaptor adaptor(parser.data());
    auto added = adaptor.addToScene(&scene, animation);
    ASSERT_TRUE(added) << added.unwrap_err();
}

/// Adds the file's animations to the skeletons already in the scene; its meshes are discarded.
inline void loadAnimationOnly(Scene &scene, SkinAnimationSystem *animation, const std::string &path) {
    GLTFParser parser(path);
    GLTFSceneAdaptor adaptor(parser.data());
    adaptor.addAnimationsToScene(&scene, animation);
}

/// Pulls the mannequin's right hand 1 cm toward +z each frame after the animation poses it.
class IKSystem : public SystemBase {
public:
    explicit IKSystem(Skeleton *skeleton) : skeleton_(skeleton) {}

    void update() override {
        const int hand_id = skeleton_->getJointId("characters3d.com___R_Hand");
        ASSERT_GE(hand_id, 0);

        auto *hand = skeleton_->getJoint(hand_id);
        ASSERT_NE(hand, nullptr);

        const Eigen::Vector3d initial = hand->frame().worldOrigin().cast<double>();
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
        skeleton_->solveIK({eff}, opt);
        const Eigen::Vector3d final_pos = hand->frame().worldOrigin().cast<double>();
        EXPECT_LT((final_pos - target).norm(), 1.5e-2);
    }

private:
    Skeleton *skeleton_{nullptr};
};

} // namespace vernon::render::testing

#endif

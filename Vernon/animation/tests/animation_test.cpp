#include "animation/animation.h"

#include <Eigen/Geometry>
#include <gtest/gtest.h>

namespace {

using namespace vernon;

// NOLINTBEGIN(readability-magic-numbers)

constexpr float quarter_turn = static_cast<float>(EIGEN_PI / 2);

Eigen::VectorXf xyzw(const Eigen::Quaternionf &rotation) {
    return Eigen::Vector4f(rotation.x(), rotation.y(), rotation.z(), rotation.w());
}

Eigen::VectorXf aboutZ(float radians) {
    return xyzw(Eigen::Quaternionf(Eigen::AngleAxisf(radians, Eigen::Vector3f::UnitZ())));
}

KeyFrame keys(InterpolationType interpolation, TransformChannel channel, std::vector<float> times,
              std::vector<Eigen::VectorXf> values) {
    KeyFrame key_frame;
    key_frame.interpolation = interpolation;
    key_frame.channel = channel;
    key_frame.timeStamp = std::move(times);
    key_frame.transform = std::move(values);
    return key_frame;
}

TEST(AnimationSampleTest, StepHoldsTheEarlierKey) {
    const KeyFrame turn =
        keys(InterpolationType::Step, TransformChannel::Rotation, {0.0F, 1.0F}, {aboutZ(0.0F), aboutZ(quarter_turn)});
    const Eigen::VectorXf held = sample(turn, 0.75F);
    ASSERT_EQ(held.size(), 4);
    EXPECT_TRUE(held.isApprox(aboutZ(0.0F), 1e-6F)) << held.transpose();
    EXPECT_TRUE(sample(turn, 1.0F).isApprox(aboutZ(quarter_turn), 1e-6F));

    const KeyFrame move = keys(InterpolationType::Step, TransformChannel::Translation, {0.0F, 1.0F},
                               {Eigen::Vector3f(1.0F, 2.0F, 3.0F), Eigen::Vector3f(4.0F, 5.0F, 6.0F)});
    EXPECT_EQ(sample(move, 0.5F), Eigen::VectorXf(Eigen::Vector3f(1.0F, 2.0F, 3.0F)));
}

TEST(AnimationSampleTest, LinearSlerpsRotationsAndLerpsVectors) {
    const KeyFrame turn =
        keys(InterpolationType::Linear, TransformChannel::Rotation, {0.0F, 1.0F}, {aboutZ(0.0F), aboutZ(quarter_turn)});
    EXPECT_TRUE(sample(turn, 0.5F).isApprox(aboutZ(quarter_turn / 2), 1e-6F));

    const KeyFrame move = keys(InterpolationType::Linear, TransformChannel::Translation, {1.0F, 3.0F},
                               {Eigen::Vector3f::Zero(), Eigen::Vector3f(2.0F, 4.0F, 6.0F)});
    EXPECT_TRUE(sample(move, 2.0F).isApprox(Eigen::Vector3f(1.0F, 2.0F, 3.0F), 1e-6F));
}

TEST(AnimationSampleTest, CubicSplineScalesTangentsByTheKeySpan) {
    KeyFrame move = keys(InterpolationType::CubicSpline, TransformChannel::Translation, {0.0F, 2.0F},
                         {Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitX()});
    move.in_tangent = {Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero()};
    move.out_tangent = {Eigen::Vector3f::UnitX(), Eigen::Vector3f::Zero()};
    // At a quarter of the span: 0.15625 from the values, plus 2 * 0.140625 from the out-tangent of 1 per second.
    EXPECT_NEAR(sample(move, 0.5F).x(), 0.4375F, 1e-6F);

    KeyFrame turn = keys(InterpolationType::CubicSpline, TransformChannel::Rotation, {0.0F, 1.0F},
                         {aboutZ(0.0F), aboutZ(quarter_turn)});
    turn.in_tangent = {Eigen::Vector4f::Zero(), Eigen::Vector4f::Zero()};
    turn.out_tangent = turn.in_tangent;
    EXPECT_TRUE(sample(turn, 0.5F).isApprox(aboutZ(quarter_turn / 2), 1e-6F));
}

TEST(AnimationSampleTest, HoldsTheEndKeysAsUnitRotations) {
    const KeyFrame turn = keys(InterpolationType::Linear, TransformChannel::Rotation, {1.0F, 2.0F},
                               {2.0F * aboutZ(0.0F), 2.0F * aboutZ(quarter_turn)});
    EXPECT_TRUE(sample(turn, 0.0F).isApprox(aboutZ(0.0F), 1e-6F));
    EXPECT_TRUE(sample(turn, 5.0F).isApprox(aboutZ(quarter_turn), 1e-6F));
}

TEST(AnimationClipTest, AClipLastsUntilItsLatestKey) {
    AnimationClip clip;
    EXPECT_EQ(duration(clip), 0.0F);
    clip.key_frames.push_back(keys(InterpolationType::Linear, TransformChannel::Rotation, {0.5F, 2.5F},
                                   {aboutZ(0.0F), aboutZ(quarter_turn)}));
    clip.key_frames.push_back(keys(InterpolationType::Linear, TransformChannel::Translation, {}, {}));
    clip.key_frames.push_back(keys(InterpolationType::Step, TransformChannel::Translation, {0.0F, 1.0F},
                                   {Eigen::Vector3f::Zero(), Eigen::Vector3f::Ones()}));
    EXPECT_EQ(duration(clip), 2.5F);
}

TEST(RootMotionTest, TheRootsDriftIsRemovedEvenlyAndReturnedPerSecond) {
    // The hips of skeleton 1 bob while walking 2 m along z over 2 s; another joint's keys stay as they are.
    KeyFrame hips =
        keys(InterpolationType::CubicSpline, TransformChannel::Translation, {1.0F, 2.0F, 3.0F},
             {Eigen::Vector3f(0.0F, 1.0F, 0.0F), Eigen::Vector3f(0.1F, 0.9F, 1.2F), Eigen::Vector3f(0.0F, 1.0F, 2.0F)});
    hips.joint_index = {{1, 4}};
    hips.in_tangent.assign(3, Eigen::Vector3f(0.0F, 0.0F, 1.0F));
    hips.out_tangent.assign(3, Eigen::Vector3f(0.0F, 0.0F, 1.0F));
    KeyFrame other = keys(InterpolationType::Linear, TransformChannel::Translation, {0.0F, 1.0F},
                          {Eigen::Vector3f::Zero(), Eigen::Vector3f(5.0F, 0.0F, 0.0F)});
    other.joint_index = {{1, 2}};
    AnimationClip clip{"walk", {other, hips}};

    const Eigen::Vector3f rate = removeRootMotion(clip, 1, 4);
    EXPECT_TRUE(rate.isApprox(Eigen::Vector3f(0.0F, 0.0F, 1.0F))) << rate.transpose();
    const KeyFrame &in_place = clip.key_frames[1];
    EXPECT_TRUE(in_place.transform[1].isApprox(Eigen::Vector3f(0.1F, 0.9F, 0.2F))) << in_place.transform[1].transpose();
    EXPECT_TRUE(in_place.transform[2].isApprox(in_place.transform[0]));
    EXPECT_TRUE(in_place.out_tangent[0].isZero());
    EXPECT_TRUE(in_place.in_tangent[2].isZero());
    EXPECT_EQ(clip.key_frames[0].transform[1], Eigen::VectorXf(Eigen::Vector3f(5.0F, 0.0F, 0.0F)));

    EXPECT_TRUE(removeRootMotion(clip, 0, 4).isZero()) << "skeleton 0 has no keys on joint 4";
}

// NOLINTEND(readability-magic-numbers)

} // namespace

#include "animation/ik.h"
#include <gtest/gtest.h>

using namespace vernon;
using namespace vernon::utils;

namespace {

void buildTwoBoneChain(Transform3f &hip, Transform3f &knee, Transform3f &ankle) {
    hip.setTransformParent(nullptr);
    knee.setTransformParent(&hip);
    ankle.setTransformParent(&knee);
    hip.setRelativeFrame(Eigen::Vector3f::Zero(), Eigen::Matrix3f::Identity());
    knee.setRelativeFrame(Eigen::Vector3f(0.f, 1.f, 0.f), Eigen::Matrix3f::Identity());
    ankle.setRelativeFrame(Eigen::Vector3f(0.f, 1.f, 0.f), Eigen::Matrix3f::Identity());
}

} // namespace

TEST(IkTest, TwoBoneReachesTargetOnGround) {
    Transform3f hip, knee, ankle;
    buildTwoBoneChain(hip, knee, ankle);

    Eigen::Vector3f target(0.3f, 0.f, 0.2f);
    Eigen::Vector3f pole(0.f, 0.f, 1.f);
    ASSERT_TRUE(solveTwoBoneIK(&hip, &knee, &ankle, target, pole, 4));

    Eigen::Vector3f foot = ankle.worldOrigin();
    EXPECT_NEAR((foot - target).norm(), 0.f, 8e-2f);
}

TEST(IkTest, CcdThreeBoneReachesNearTarget) {
    Transform3f a, b, c, d;
    a.setTransformParent(nullptr);
    b.setTransformParent(&a);
    c.setTransformParent(&b);
    d.setTransformParent(&c);
    a.setRelativeFrame(Eigen::Vector3f::Zero(), Eigen::Matrix3f::Identity());
    b.setRelativeFrame(Eigen::Vector3f(0.5f, 0.f, 0.f), Eigen::Matrix3f::Identity());
    c.setRelativeFrame(Eigen::Vector3f(0.5f, 0.f, 0.f), Eigen::Matrix3f::Identity());
    d.setRelativeFrame(Eigen::Vector3f(0.5f, 0.f, 0.f), Eigen::Matrix3f::Identity());

    Eigen::Vector3f target(1.2f, 0.4f, 0.3f);
    std::vector<Transform3f *> chain = {&a, &b, &c, &d};
    EXPECT_TRUE(solveCcdIK(chain, target, 24, 5e-2f));
    EXPECT_NEAR((d.worldOrigin() - target).norm(), 0.f, 6e-2f);
}

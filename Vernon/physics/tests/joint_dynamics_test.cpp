#include "model/model_assets.h"
#include "physics/articulation.h"

#include <gtest/gtest.h>

namespace vernon {
namespace physics {
namespace {

Actuator actuator(MotorControl control, f64 kp, f64 kv, f64 gear = 1.0) {
    Actuator made;
    made.motor.control = control;
    made.motor.kp = kp;
    made.motor.kv = kv;
    made.gear = gear;
    return made;
}

TEST(MotorForceTest, ServosTrackTheirControlOnTheMotorSideOfTheGear) {
    // A joint at 0.25 moving at 0.5 is, through a gear of 2, a motor at 0.5 moving at 1.
    Actuator position = actuator(MotorControl::Position, 10.0, 1.0, 2.0);
    position.control = 1.0;
    EXPECT_DOUBLE_EQ(motorForce(position, 0.25, 0.5), 10.0 * 0.5 - 1.0);

    Actuator velocity = actuator(MotorControl::Velocity, 0.0, 2.0, 2.0);
    velocity.control = 3.0;
    EXPECT_DOUBLE_EQ(motorForce(velocity, 0.25, 0.5), 2.0 * (3.0 - 1.0));

    Actuator torque = actuator(MotorControl::Torque, 0.0, 0.0);
    torque.control = -0.5;
    EXPECT_DOUBLE_EQ(motorForce(torque, 7.0, 7.0), -0.5);
}

TEST(MotorForceTest, ForceIsClampedToTheControlRangeEffortLimitAndDcSaturation) {
    Actuator torque = actuator(MotorControl::Torque, 0.0, 0.0);
    torque.control = 3.0;
    torque.motor.effort_limit = 2.0;
    EXPECT_DOUBLE_EQ(motorForce(torque, 0.0, 0.0), 2.0);
    torque.control_range = Interval{-1.0, 1.0};
    EXPECT_DOUBLE_EQ(motorForce(torque, 0.0, 0.0), 1.0);

    // Saturation 10 falls to 0 at the velocity limit 5, and the effort limit 8 caps it at rest.
    Actuator dc = actuator(MotorControl::Torque, 0.0, 0.0);
    dc.motor.effort_limit = 8.0;
    dc.motor.dc = DcSaturation{10.0, 5.0};
    dc.control = 100.0;
    EXPECT_DOUBLE_EQ(motorForce(dc, 0.0, 0.0), 8.0);
    EXPECT_DOUBLE_EQ(motorForce(dc, 0.0, 2.5), 5.0);
    EXPECT_DOUBLE_EQ(motorForce(dc, 0.0, 6.0), 0.0);
    dc.control = -100.0;
    EXPECT_DOUBLE_EQ(motorForce(dc, 0.0, 6.0), -8.0);
    EXPECT_DOUBLE_EQ(motorForce(dc, 0.0, -2.5), -5.0);
}

TEST(SkeletonAssetJointTest, OnlyAnAxialJointHasASpring) {
    SkeletonAsset skeleton;
    skeleton.bones = {{"body", none, {}}};
    skeleton.joints = {{"base"}};
    skeleton.joints[0].type = JointType::Free;
    skeleton.joints[0].stiffness = 1.0;
    EXPECT_TRUE(skeleton.validate().is_err());
    skeleton.joints[0].type = JointType::Prismatic;
    EXPECT_TRUE(skeleton.validate()) << skeleton.validate().unwrap_err();
}

} // namespace
} // namespace physics
} // namespace vernon

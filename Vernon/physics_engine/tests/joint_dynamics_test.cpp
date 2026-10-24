#include "physics_engine/articulation.h"
#include "physics_engine/collision_detector.h"
#include "physics_engine/simulation.h"
#include "scene/model_assets.h"
#include "scene/transform_hierarchy.h"
#include "world/name.h"

#include <gtest/gtest.h>

namespace vernon {
namespace physics {
namespace {

using world::Entity;
using Rigid = utils::RigidTransform<f64, 3>;
using Rotation = utils::Rotation<f64, 3>;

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

/// A unit mass sliding along world x, where gravity does not act, on a prismatic joint out of a root at the origin.
class JointDynamicsTest : public ::testing::Test {
protected:
    JointDynamicsTest() { world_.addDerivation<TransformHierarchy>(); }

    Entity place(Entity parent = {}) {
        const Entity entity = world_.create();
        EXPECT_TRUE(
            world_.emplace(entity, ParentFromLocal{parent, Rigid::from(Rotation{}, Eigen::Vector3d::Zero()).unwrap()}));
        return entity;
    }

    /// Makes the slider with `dynamics` on its joint, driven by `driver` when there is one, `q` from rest along its
    /// first coordinate and moving at `v` along its first velocity coordinate.
    void slide(const JointDynamics &dynamics, const Option<Actuator> &driver = none, f64 q = 0.0, f64 v = 0.0,
               kinematics::JointParam param = kinematics::PrismaticJointParam(Eigen::Vector3f::UnitX())) {
        root_ = place();
        joint_ = place(root_);
        EXPECT_TRUE(world_.emplace(joint_, world::Name{"slide"}));
        EXPECT_TRUE(world_.emplace(joint_, Joint{std::move(param), dynamics}));
        if (driver) {
            EXPECT_TRUE(world_.emplace(joint_, *driver));
        }
        const Entity body = place(joint_);
        EXPECT_TRUE(world_.emplace(body, world::Name{"body"}));
        EXPECT_TRUE(world_.emplace(body, BodyInertia{1.0, Eigen::Matrix3d::Identity() * 1e-4}));
        ASSERT_TRUE(articulate(world_, root_, {body}));
        Articulation &state = world_.write<Articulation>(root_)->get();
        state.q(0) += q;
        state.v(0) = v;
        ASSERT_TRUE(poseLinks(world_, root_));
    }

    Result<Unit, std::string> stepOnce(f64 tau = 0.0) {
        world_.write<Articulation>(root_)->get().tau.setConstant(tau);
        return simulate(world_, {}, time_step);
    }

    void step(int count = 1, f64 tau = 0.0) {
        for (int i = 0; i < count; ++i) {
            const auto stepped = stepOnce(tau);
            ASSERT_TRUE(stepped) << stepped.unwrap_err();
        }
    }

    f64 q() const { return world_.get<Articulation>(root_)->get().q(0); }
    f64 v() const { return world_.get<Articulation>(root_)->get().v(0); }

    static constexpr f64 time_step = 0.01;
    world::World world_{world::WorldOptions{1}};
    Entity root_;
    Entity joint_;
};

TEST_F(JointDynamicsTest, ArmatureAddsToTheMassAForceAccelerates) {
    slide(JointDynamics{0.0, 0.0, 0.0, 0.0, 1.0});
    step(1, 2.0);
    EXPECT_NEAR(v(), time_step * 2.0 / (1.0 + 1.0), 1e-12);
}

TEST_F(JointDynamicsTest, DampingActsOnTheVelocityAtTheStepsEnd) {
    // Explicitly, damping 1000 over 0.01 s would turn the velocity 1 into -9.
    slide(JointDynamics{1000.0}, none, 0.0, 1.0);
    step();
    EXPECT_NEAR(v(), 1.0 / (1.0 + time_step * 1000.0), 1e-12);
}

TEST_F(JointDynamicsTest, ASpringPullsTowardItsReference) {
    slide(JointDynamics{0.0, 0.0, 4.0, 0.5});
    step();
    EXPECT_NEAR(v(), time_step * 4.0 * 0.5, 1e-12);

    // Undamped at sqrt(4) rad/s, it swings through its reference after a quarter period.
    step(static_cast<int>(std::round(EIGEN_PI / 4.0 / time_step)) - 1);
    EXPECT_NEAR(q(), 0.5, 0.02);
    EXPECT_NEAR(v(), 2.0 * 0.5, 0.05);
}

TEST_F(JointDynamicsTest, DryFrictionHoldsAJointUntilAForceExceedsIt) {
    slide(JointDynamics{0.0, 1.0});
    step(10, 0.5);
    EXPECT_NEAR(v(), 0.0, 1e-3);
    EXPECT_NEAR(q(), 0.0, 1e-4);
    step(1, 3.0);
    EXPECT_NEAR(v(), time_step * (3.0 - 1.0), 1e-3);
}

TEST_F(JointDynamicsTest, DryFrictionStopsASlidingJointWithoutReversingIt) {
    slide(JointDynamics{0.0, 10.0}, none, 0.0, 1.0);
    step(5);
    EXPECT_NEAR(v(), 1.0 - 5 * time_step * 10.0, 1e-3);
    step(15);
    EXPECT_NEAR(v(), 0.0, 1e-3);
    EXPECT_NEAR(q(), 0.5 * 1.0 * 1.0 / 10.0, 0.01);
}

TEST_F(JointDynamicsTest, AnActuatorDrivesItsJointThroughItsGear) {
    Actuator servo = actuator(MotorControl::Position, 100.0, 20.0, 2.0);
    servo.control = 1.0;
    slide(JointDynamics{}, servo);
    step();
    // The motor at 0 pushes 100 toward 1; the joint feels twice that.
    EXPECT_DOUBLE_EQ(world_.get<Actuator>(joint_)->get().force, 100.0);
    EXPECT_NEAR(v(), time_step * 200.0, 1e-12);

    step(300);
    EXPECT_NEAR(q(), 0.5, 1e-3);
    EXPECT_NEAR(world_.get<Actuator>(joint_)->get().force, 0.0, 0.1);
}

TEST_F(JointDynamicsTest, ASpringOrActuatorNeedsOneDegreeOfFreedom) {
    slide(JointDynamics{0.0, 0.0, 1.0}, none, 0.0, 0.0, kinematics::SphericalJointParam{});
    EXPECT_TRUE(stepOnce().is_err());
}

TEST_F(JointDynamicsTest, NegativeDampingFailsTheStep) {
    slide(JointDynamics{-1.0});
    EXPECT_TRUE(stepOnce().is_err());
}

} // namespace
} // namespace physics
} // namespace vernon

#include "robotics/locomotion/convex_mpc.h"
#include "robotics/locomotion/gait.h"

#include <gtest/gtest.h>

using namespace vernon;
using robotics::Gait;
using robotics::GaitKind;
using robotics::leg_count;

namespace {

constexpr int front_left = 0;
constexpr int front_right = 1;
constexpr int back_left = 2;
constexpr int back_right = 3;
constexpr f64 gravity = 9.80665;

robotics::ConvexMpcOptions options() {
    robotics::ConvexMpcOptions options;
    options.mass = 3.0;
    options.body_inertia = Eigen::Vector3d(0.004, 0.012, 0.014).asDiagonal();
    options.max_force = 40.0;
    return options;
}

/// A body standing still 0.14 m over its feet, which hold it in every segment.
robotics::ConvexMpcProblem standing(const robotics::ConvexMpcOptions &options) {
    robotics::ConvexMpcProblem problem;
    problem.state.position = Eigen::Vector3d(0, 0, 0.14);
    problem.reference.assign(options.horizon, problem.state);
    problem.feet = {Eigen::Vector3d(0.1, 0.06, -0.14), Eigen::Vector3d(0.1, -0.06, -0.14),
                    Eigen::Vector3d(-0.1, 0.06, -0.14), Eigen::Vector3d(-0.1, -0.06, -0.14)};
    problem.contacts.assign(options.horizon, {true, true, true, true});
    return problem;
}

Eigen::Vector3d total(const robotics::LegArray<Eigen::Vector3d> &forces) {
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (const Eigen::Vector3d &force : forces) {
        sum += force;
    }
    return sum;
}

} // namespace

TEST(GaitTest, TrotStandsOnDiagonalPairs) {
    const Gait gait = Gait::of(GaitKind::Trot);
    for (i64 segment = 0; segment < 20; ++segment) {
        EXPECT_EQ(gait.standsIn(front_left, segment), gait.standsIn(back_right, segment)) << segment;
        EXPECT_EQ(gait.standsIn(front_right, segment), gait.standsIn(back_left, segment)) << segment;
        EXPECT_NE(gait.standsIn(front_left, segment), gait.standsIn(front_right, segment)) << segment;
    }
}

TEST(GaitTest, PaceStandsOnSidePairsAndBoundOnEndPairs) {
    const Gait pace = Gait::of(GaitKind::Pace);
    const Gait bound = Gait::of(GaitKind::Bound);
    for (i64 segment = 0; segment < 20; ++segment) {
        EXPECT_EQ(pace.standsIn(front_left, segment), pace.standsIn(back_left, segment)) << segment;
        EXPECT_NE(pace.standsIn(front_left, segment), pace.standsIn(front_right, segment)) << segment;
        EXPECT_EQ(bound.standsIn(front_left, segment), bound.standsIn(front_right, segment)) << segment;
        EXPECT_FALSE(bound.standsIn(front_left, segment) && bound.standsIn(back_left, segment)) << segment;
    }
}

TEST(GaitTest, EveryLegStandsItsShareOfTheCycle) {
    for (const GaitKind kind : robotics::gait_kinds) {
        const Gait gait = Gait::of(kind);
        for (int leg = 0; leg < leg_count; ++leg) {
            constexpr i64 segments = 10 * 13 * 16;
            i64 standing = 0;
            for (i64 segment = 0; segment < segments; ++segment) {
                standing += gait.standsIn(leg, segment) ? 1 : 0;
            }
            EXPECT_NEAR(static_cast<f64>(standing) / segments, gait.stances[leg] / gait.periods[leg],
                        1.0 / gait.periods[leg])
                << robotics::gaitName(kind) << " leg " << leg;
        }
    }
}

TEST(GaitTest, APhaseRunsThroughTheStanceThenTheSwing) {
    // MIT's trot lands the front right leg at the cycle's start and the front left half a cycle later.
    const Gait gait = Gait::of(GaitKind::Trot);
    const robotics::LegPhase landed = gait.phase(front_right, 0.0);
    EXPECT_TRUE(landed.contact);
    EXPECT_DOUBLE_EQ(landed.stance, 0.0);
    const robotics::LegPhase standing = gait.phase(front_right, 2.5);
    EXPECT_TRUE(standing.contact);
    EXPECT_DOUBLE_EQ(standing.stance, 0.5);
    const robotics::LegPhase swinging = gait.phase(front_right, 7.5);
    EXPECT_FALSE(swinging.contact);
    EXPECT_DOUBLE_EQ(swinging.swing, 0.5);
    EXPECT_FALSE(gait.phase(front_left, 2.5).contact);
    EXPECT_DOUBLE_EQ(gait.stanceTime(front_right, 0.02), 0.1);
    EXPECT_DOUBLE_EQ(gait.swingTime(front_right, 0.02), 0.1);
}

TEST(ConvexMpcTest, AStandingBodyIsHeldUpByItsWeightSharedByItsFeet) {
    const robotics::ConvexMpc mpc(options());
    const auto forces = mpc.solve(standing(mpc.options()));
    ASSERT_TRUE(forces) << forces.unwrap_err();
    const f64 weight = mpc.options().mass * gravity;
    EXPECT_NEAR(total(forces.unwrap()).z(), weight, 0.02 * weight);
    EXPECT_LT(total(forces.unwrap()).head<2>().norm(), 0.02 * weight);
    for (const Eigen::Vector3d &force : forces.unwrap()) {
        EXPECT_NEAR(force.z(), weight / 4, 0.05 * weight);
    }
}

TEST(ConvexMpcTest, ALegInTheAirPushesNothing) {
    const robotics::ConvexMpc mpc(options());
    robotics::ConvexMpcProblem problem = standing(mpc.options());
    for (robotics::LegArray<bool> &contact : problem.contacts) {
        contact[front_left] = false;
        contact[back_right] = false;
    }
    const auto forces = mpc.solve(problem);
    ASSERT_TRUE(forces) << forces.unwrap_err();
    EXPECT_EQ(forces.unwrap()[front_left], Eigen::Vector3d::Zero());
    EXPECT_EQ(forces.unwrap()[back_right], Eigen::Vector3d::Zero());
    const f64 weight = mpc.options().mass * gravity;
    EXPECT_NEAR(total(forces.unwrap()).z(), weight, 0.05 * weight);
}

TEST(ConvexMpcTest, ForcesStayInTheirFrictionPyramidsAndBelowTheirLimit) {
    const robotics::ConvexMpc mpc(options());
    robotics::ConvexMpcProblem problem = standing(mpc.options());
    for (usize i = 0; i < problem.reference.size(); ++i) {
        problem.reference[i].velocity = Eigen::Vector3d(3.0, -2.0, 0.0);
        problem.reference[i].position += problem.reference[i].velocity * 0.03 * static_cast<f64>(i + 1);
    }
    const auto forces = mpc.solve(problem);
    ASSERT_TRUE(forces) << forces.unwrap_err();
    const f64 mu = mpc.options().friction;
    // OSQP meets its constraints to within its tolerance.
    constexpr f64 slack = 0.02;
    bool pushes_forward = false;
    for (const Eigen::Vector3d &force : forces.unwrap()) {
        EXPECT_LE(std::abs(force.x()), mu * force.z() + slack) << force.transpose();
        EXPECT_LE(std::abs(force.y()), mu * force.z() + slack) << force.transpose();
        EXPECT_LE(force.z(), mpc.options().max_force + slack);
        pushes_forward = pushes_forward || force.x() > 0.5 * mu * force.z();
    }
    EXPECT_TRUE(pushes_forward) << "the reference ahead should make the feet push forward";
}

TEST(ConvexMpcTest, AProblemOfTheWrongHorizonIsAnError) {
    const robotics::ConvexMpc mpc(options());
    robotics::ConvexMpcProblem problem = standing(mpc.options());
    problem.reference.pop_back();
    EXPECT_FALSE(mpc.solve(problem));
}

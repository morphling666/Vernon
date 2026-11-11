#include "asset/asset_service.h"
#include "physics/batch_physics.h"
#include "physics/physics_material.h"
#include "program/core/program_provider.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>

#if defined(VERNON_PHYSICS_TEST_PROGRAMS)

namespace vernon {
namespace physics {
namespace {

// A free joint's configuration is its rotation (w, x, y, z) then its position; its velocity is the angular velocity
// then the linear velocity of its origin, both along world axes.
constexpr usize free_z = 6;

class BatchPhysicsTest : public ::testing::Test {
protected:
    void SetUp() override {
        asset::AssetServiceConfig config;
        config.addProvider<program::ProgramProvider>();
        ASSERT_TRUE(asset::AssetService::init(std::move(config)));
        auto provider = asset::AssetService::provider<program::ProgramProvider>();
        ASSERT_TRUE(provider) << provider.unwrap_err();
        ASSERT_TRUE(provider.unwrap().get().mount(VERNON_PHYSICS_TEST_PROGRAMS));
    }

    void TearDown() override { asset::AssetService::destroy(); }

    std::unique_ptr<BatchPhysics> batch(const std::string &name) {
        const std::filesystem::path world =
            std::filesystem::path(VERNON_PHYSICS_TEST_PROGRAMS) / "worlds" / (name + ".world.json");
        auto loaded = BatchPhysics::load("physics/tests/" + name, world);
        EXPECT_TRUE(loaded) << loaded.unwrap_err();
        return loaded ? std::move(loaded).unwrap() : nullptr;
    }

    static std::vector<f64> read(const BatchPhysics &batch, const std::string &name) {
        auto values = batch.read<f64>(name);
        EXPECT_TRUE(values) << values.unwrap_err();
        return values ? std::move(values).unwrap() : std::vector<f64>{};
    }

    static void step(BatchPhysics &batch) {
        auto stepped = batch.step();
        ASSERT_TRUE(stepped) << stepped.unwrap_err();
    }

    /// Starts the batch's unit ball of radius 0.5 at `height` moving at `velocity`.
    static void placeBall(BatchPhysics &batch, f64 height, const Eigen::Vector3d &velocity) {
        const std::vector<f64> q{1.0, 0.0, 0.0, 0.0, 0.0, 0.0, height};
        const std::vector<f64> v{0.0, 0.0, 0.0, velocity.x(), velocity.y(), velocity.z()};
        ASSERT_TRUE(batch.write("state.q", q.data(), q.size() * sizeof(f64)));
        ASSERT_TRUE(batch.write("state.v", v.data(), v.size() * sizeof(f64)));
    }
};

TEST_F(BatchPhysicsTest, AWorldFileNamesTheStepItBinds) {
    auto pendulum = batch("pendulum");
    ASSERT_TRUE(pendulum);
    EXPECT_EQ(pendulum->worlds(), 1u);
    EXPECT_EQ(pendulum->real(), VERNON_DATA_F64);
    EXPECT_EQ(pendulum->links(), std::vector<std::string>{"bob"});
    ASSERT_NE(pendulum->find("state.q"), nullptr);
    EXPECT_EQ(pendulum->find("state.q")->shape, (std::vector<u64>{1, 1}));
    EXPECT_FALSE(pendulum->read<f64>("state.w"));
    EXPECT_FALSE(pendulum->write("state.q", nullptr, 3));
    const auto wrong = BatchPhysics::load("physics/tests/ball", std::filesystem::path(VERNON_PHYSICS_TEST_PROGRAMS) /
                                                                    "worlds" / "pendulum.world.json");
    EXPECT_FALSE(wrong);
}

TEST_F(BatchPhysicsTest, APendulumSwingsAtItsSmallAngleRate) {
    auto pendulum = batch("pendulum");
    ASSERT_TRUE(pendulum);
    const f64 swing = 0.1;
    const std::vector<f64> q{swing};
    ASSERT_TRUE(pendulum->write("state.q", q.data(), sizeof(f64)));

    // A small swing of a unit point mass one meter below its hinge is harmonic at sqrt(g).
    const f64 rate = std::sqrt(gravity_acc / (1.0 + 1e-4));
    const int quarter_period = static_cast<int>(std::round(EIGEN_PI / 2 / rate / pendulum->timeStep()));
    for (int i = 0; i < quarter_period; ++i) {
        step(*pendulum);
    }
    EXPECT_NEAR(read(*pendulum, "state.q")[0], 0.0, 0.01);
    EXPECT_NEAR(read(*pendulum, "state.v")[0], -swing * rate, 0.01);
}

TEST_F(BatchPhysicsTest, AJointStopHoldsItsLinkAtTheLimit) {
    auto pendulum = batch("limited_pendulum");
    ASSERT_TRUE(pendulum);
    // Free, it would swing out to about 0.64 rad; its stops are at 0.2.
    const std::vector<f64> v{2.0};
    ASSERT_TRUE(pendulum->write("state.v", v.data(), sizeof(f64)));

    f64 widest = 0.0;
    for (int i = 0; i < 2000; ++i) {
        step(*pendulum);
        widest = std::max(widest, std::abs(read(*pendulum, "state.q")[0]));
    }
    EXPECT_NEAR(widest, 0.2, 1e-3);
}

TEST_F(BatchPhysicsTest, ABallFallsAndRestsOnTheGround) {
    auto ball = batch("ball");
    ASSERT_TRUE(ball);
    placeBall(*ball, 0.7, Eigen::Vector3d::Zero());
    for (int i = 0; i < 200; ++i) {
        step(*ball);
    }
    EXPECT_NEAR(read(*ball, "state.q")[free_z], 0.5, 1e-3);
    const std::vector<f64> force = read(*ball, "sensors.contact_forces");
    EXPECT_NEAR(force[2], gravity_acc, 1e-2 * gravity_acc);
}

TEST_F(BatchPhysicsTest, AFastBallLandsWithinAStepWithoutBouncing) {
    auto ball = batch("ball");
    ASSERT_TRUE(ball);
    placeBall(*ball, 1.0, Eigen::Vector3d(0.0, 0.0, -8.0));
    f64 lowest = 1.0;
    f64 rising = 0.0;
    for (int i = 0; i < 50; ++i) {
        step(*ball);
        lowest = std::min(lowest, read(*ball, "state.q")[free_z]);
        rising = std::max(rising, read(*ball, "state.v")[5]);
    }
    EXPECT_GT(lowest, 0.5 - 1e-3);
    EXPECT_LT(rising, 0.05);
}

TEST_F(BatchPhysicsTest, FrictionTurnsASlidingBallToRolling) {
    auto ball = batch("ball");
    ASSERT_TRUE(ball);
    placeBall(*ball, 0.5, Eigen::Vector3d(1.0, 0.0, 0.0));
    for (int i = 0; i < 100; ++i) {
        step(*ball);
    }
    // Friction at the contact point conserves the angular momentum about it, so the ball rolls at 5/7 of its speed.
    const std::vector<f64> v = read(*ball, "state.v");
    EXPECT_NEAR(v[3], 5.0 / 7.0, 0.05);
    EXPECT_NEAR(v[1], v[3] / 0.5, 0.1);
}

TEST_F(BatchPhysicsTest, ACompliantBallSinksByItsWeightOverItsStiffness) {
    auto ball = batch("soft_ball");
    ASSERT_TRUE(ball);
    // The batch's ball has a contact stiffness of 1000.
    placeBall(*ball, 0.5, Eigen::Vector3d::Zero());
    for (int i = 0; i < 2000; ++i) {
        step(*ball);
    }
    EXPECT_NEAR(read(*ball, "state.q")[free_z], 0.5 - gravity_acc / 1000.0, 2e-4);
}

TEST_F(BatchPhysicsTest, ABallBouncesByItsRestitutionOnlyAboveTheBounceSpeed) {
    auto ball = batch("bouncy_ball");
    ASSERT_TRUE(ball);
    // The batch's ball and ground have a restitution of 0.5.
    const auto rising = [&](f64 speed) {
        placeBall(*ball, 0.52, Eigen::Vector3d(0.0, 0.0, -speed));
        f64 fastest = 0.0;
        for (int i = 0; i < 30; ++i) {
            step(*ball);
            fastest = std::max(fastest, read(*ball, "state.v")[5]);
        }
        return fastest;
    };
    EXPECT_NEAR(rising(4.0), 0.5 * (4.0 + gravity_acc * ball->timeStep()), 0.1);
    EXPECT_LT(rising(0.5 * bounce_speed), 0.05);
}

TEST_F(BatchPhysicsTest, LittleDogStandsInEveryWorldOfItsBatch) {
    auto dog = batch("littledog_stand");
    ASSERT_TRUE(dog);
    ASSERT_EQ(dog->worlds(), 2u);
    for (int i = 0; i < 60; ++i) {
        step(*dog);
    }
    const std::vector<f64> q = read(*dog, "state.q");
    const std::vector<f64> v = read(*dog, "state.v");
    const usize configs = q.size() / dog->worlds();
    const usize dofs = v.size() / dog->worlds();
    // The physics tests' standing LittleDog settles to this height on the same Step run from Python.
    EXPECT_NEAR(q[free_z], 0.15565, 1e-4);
    for (usize index = 0; index < configs; ++index) {
        EXPECT_EQ(q[index], q[configs + index]) << "configuration " << index;
    }
    for (usize index = 0; index < dofs; ++index) {
        EXPECT_LT(std::abs(v[index]), 0.1) << "velocity " << index;
    }

    const std::vector<f64> inertia = read(*dog, "parameters.inertia");
    const usize links = dog->links().size();
    const usize fields = inertia.size() / (dog->worlds() * links);
    f64 mass = 0.0;
    for (usize link = 0; link < links; ++link) {
        mass += inertia[link * fields];
    }
    const std::vector<f64> forces = read(*dog, "sensors.contact_forces");
    f64 lift = 0.0;
    for (usize link = 0; link < links; ++link) {
        lift += forces[link * 3 + 2];
    }
    EXPECT_NEAR(lift, mass * gravity_acc, 1e-2 * mass * gravity_acc);
}

} // namespace
} // namespace physics
} // namespace vernon

#endif

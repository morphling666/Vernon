#include "physics/ground_patch.h"
#include "physics/physics_components.h"
#include "physics/physics_system.h"
#include "robotics/locomotion/quadruped.h"
#include "testing/common.h"
#include "world/schedule.h"
#include "world/transform_hierarchy.h"

#include <chrono>
#include <cmath>
#include <gtest/gtest.h>
#include <memory>

using namespace vernon;
using robotics::GaitKind;
using robotics::LocomotionCommand;

namespace {

constexpr f64 time_step = 0.001;

/// How a walk went: where the center of mass ended and how fast it went over the walk's second half, the body's
/// heading at the end, the lowest height of the center of mass and the largest tilt of the body on the way, and the
/// controller's seconds per step.
struct Walk {
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
    f64 yaw{0.0};
    f64 lowest{std::numeric_limits<f64>::infinity()};
    f64 tilt{0.0};
    f64 control_seconds{0.0};
    bool finite{true};
};

class LocomotionTest : public AppTestEnvironment {
protected:
    void SetUp() override { reset(); }

    /// A new world of a ground plane at height 0 and LittleDog standing on it at the origin.
    void reset() {
        renew();
        const world::Entity ground = world_->create();
        ASSERT_TRUE(world_->emplace(ground, ParentFromLocal{world::Entity{}, utils::RigidTransform<f64, 3>{}}));
        ASSERT_TRUE(world_->emplace(
            ground,
            physics::Collider{geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()), {}}));
        spawnDog([](const Eigen::Vector2d &) { return 0.0; });
    }

    /// A new world of a patch of `ground` following LittleDog, which stands on it at the origin.
    void reset(physics::GroundSampler ground) {
        renew();
        auto patch = physics::GroundPatch::spawn(*world_, std::move(ground), Eigen::Vector2d::Zero());
        ASSERT_TRUE(patch) << patch.unwrap_err();
        patch_ = std::move(patch).unwrap();
        spawnDog([patch = patch_.get()](const Eigen::Vector2d &point) { return patch->height(point); });
    }

    void renew() {
        schedule_.reset();
        dog_.reset();
        patch_.reset();
        world_ = std::make_unique<world::World>(world::WorldOptions{1});
        world_->addDerivation<TransformHierarchy>();
        schedule_ = std::make_unique<world::Schedule>();
        auto added = schedule_->add<physics::PhysicsSystem>(*world_, physics::PhysicsOptions{}, Duration{time_step});
        ASSERT_TRUE(added) << added.unwrap_err();
        physics_ = &added.unwrap().get();
    }

    /// Steps the world's physics by one `time_step`.
    void step() {
        const auto ran = schedule_->run(Duration{time_step});
        EXPECT_TRUE(ran) << ran.unwrap_err();
    }

    void spawnDog(robotics::GroundHeight ground) {
        auto dog =
            robotics::Quadruped::spawn(*world_, robotics::littleDog(), Eigen::Vector2d::Zero(), 0.0, std::move(ground));
        ASSERT_TRUE(dog) << dog.unwrap_err();
        dog_ = std::move(dog).unwrap();
    }

    /// Simulates the dog under `command` for `seconds`.
    Walk walk(const LocomotionCommand &command, f64 seconds) {
        EXPECT_TRUE(world_->set(dog_->root(), command));
        Walk walk;
        const auto steps = static_cast<int>(seconds / time_step);
        Eigen::Vector3d halfway = Eigen::Vector3d::Zero();
        for (int i = 0; i < steps; ++i) {
            if (i == steps / 2) {
                halfway = dog_->state().position;
            }
            if (patch_ != nullptr) {
                EXPECT_TRUE(patch_->follow(dog_->state().position.head<2>()));
            }
            const auto start = std::chrono::steady_clock::now();
            dog_->update(time_step);
            walk.control_seconds += std::chrono::duration<f64>(std::chrono::steady_clock::now() - start).count();
            step();
            if (!dog_->articulation().q.allFinite()) {
                walk.finite = false;
                return walk;
            }
            const robotics::QuadrupedState state = dog_->state();
            const f64 ground = patch_ != nullptr ? patch_->height(state.position.head<2>()) : 0.0;
            walk.lowest = std::min(walk.lowest, state.position.z() - ground);
            walk.tilt = std::max(walk.tilt, std::acos(std::clamp(state.rotation(2, 2), -1.0, 1.0)));
        }
        const robotics::QuadrupedState state = dog_->state();
        walk.position = state.position;
        walk.velocity = (state.position - halfway) / (seconds - steps / 2 * time_step);
        walk.yaw = std::atan2(state.rotation(1, 0), state.rotation(0, 0));
        walk.control_seconds /= steps;
        return walk;
    }

    /// Stands the dog still for a moment, then walks it under `command`.
    Walk start(const LocomotionCommand &command, f64 seconds) {
        EXPECT_TRUE(walk({GaitKind::Stand, Eigen::Vector2d::Zero(), 0.0}, 0.3).finite);
        return walk(command, seconds);
    }

    std::unique_ptr<world::World> world_;
    std::unique_ptr<physics::GroundPatch> patch_;
    std::unique_ptr<robotics::Quadruped> dog_;
    // Declared after what its systems reach, so that it goes first.
    std::unique_ptr<world::Schedule> schedule_;
    const physics::PhysicsSystem *physics_{nullptr};
};

} // namespace

TEST_F(LocomotionTest, AnUpsideDownDogRestsOnItsBody) {
    Eigen::VectorXd q = dog_->articulation().q;
    q.head<4>() << 0.0, 1.0, 0.0, 0.0;
    q(6) = 0.1;
    dog_->setStateVector(q, Eigen::VectorXd::Zero(dog_->degreeOfFreedom()));
    for (int i = 0; i < 1500; ++i) {
        step();
    }
    ASSERT_TRUE(dog_->articulation().q.allFinite());
    const robotics::QuadrupedState state = dog_->state();
    EXPECT_LT(state.rotation(2, 2), -0.9);
    EXPECT_GT(state.position.z(), 0.03);
}

TEST_F(LocomotionTest, StandsStillAtItsHeight) {
    const f64 height = dog_->state().position.z();
    const Walk result = walk({GaitKind::Stand, Eigen::Vector2d::Zero(), 0.0}, 2.0);
    ASSERT_TRUE(result.finite);
    EXPECT_NEAR(result.position.z(), height, 0.01);
    EXPECT_LT(result.position.head<2>().norm(), 0.01);
    EXPECT_LT(result.tilt, 0.05);
    EXPECT_EQ(dog_->locomotion().mpcFailures(), 0U) << dog_->locomotion().mpcError();
}

TEST_F(LocomotionTest, DogsInTheirOwnWorldsStandWhereEachAloneWould) {
    // Three more dogs where the first stands, each in a world of its own on the ground every world shares: were the
    // worlds to meet, the dogs would push each other apart.
    std::vector<std::unique_ptr<robotics::Quadruped>> others;
    for (u32 w = 1; w <= 3; ++w) {
        auto dog = robotics::Quadruped::spawn(*world_, robotics::littleDog(), Eigen::Vector2d::Zero(), 0.0,
                                              [](const Eigen::Vector2d &) { return 0.0; });
        ASSERT_TRUE(dog) << dog.unwrap_err();
        ASSERT_TRUE(world_->emplace(dog.unwrap()->root(), physics::PhysicsWorld{w}));
        others.push_back(std::move(dog).unwrap());
    }
    const f64 height = dog_->state().position.z();
    EXPECT_TRUE(world_->set(dog_->root(), LocomotionCommand{GaitKind::Stand, Eigen::Vector2d::Zero(), 0.0}));
    for (const auto &dog : others) {
        EXPECT_TRUE(world_->set(dog->root(), LocomotionCommand{GaitKind::Stand, Eigen::Vector2d::Zero(), 0.0}));
    }
    for (int i = 0; i < 1000; ++i) {
        dog_->update(time_step);
        for (const auto &dog : others) {
            dog->update(time_step);
        }
        step();
    }
    ASSERT_TRUE(physics_->tier());
    EXPECT_GE(physics_->tier()->worlds, 4U);
    const Eigen::VectorXd &q = dog_->articulation().q;
    ASSERT_TRUE(q.allFinite());
    EXPECT_NEAR(dog_->state().position.z(), height, 0.01);
    EXPECT_LT(dog_->state().position.head<2>().norm(), 0.01);
    for (const auto &dog : others) {
        EXPECT_LT((dog->articulation().q - q).cwiseAbs().maxCoeff(), 1e-6) << "each world steps as the first does";
    }
}

TEST_F(LocomotionTest, TrotsAtTheCommandedVelocityFasterThanRealTime) {
    const Walk result = start({GaitKind::Trot, Eigen::Vector2d(0.3, 0.0), 0.0}, 3.0);
    ASSERT_TRUE(result.finite);
    EXPECT_NEAR(result.velocity.x(), 0.3, 0.05);
    EXPECT_NEAR(result.velocity.y(), 0.0, 0.05);
    EXPECT_LT(result.tilt, 0.2);
    EXPECT_GT(result.lowest, 0.13);
    EXPECT_EQ(dog_->locomotion().mpcFailures(), 0U) << dog_->locomotion().mpcError();
    // The controller's share of a 1 ms step, a quarter of it leaving the rest to the physics.
    EXPECT_LT(result.control_seconds, 0.25 * time_step);
}

TEST_F(LocomotionTest, TurnsAtTheCommandedRate) {
    const Walk result = start({GaitKind::Trot, Eigen::Vector2d::Zero(), 0.8}, 2.0);
    ASSERT_TRUE(result.finite);
    EXPECT_NEAR(result.yaw, 1.6, 0.3);
    EXPECT_LT(result.position.head<2>().norm(), 0.05);
    EXPECT_LT(result.tilt, 0.2);
}

TEST_F(LocomotionTest, StepsSidewaysInItsHeadingFrame) {
    const Walk result = start({GaitKind::Trot, Eigen::Vector2d(0.0, 0.15), 0.0}, 2.0);
    ASSERT_TRUE(result.finite);
    EXPECT_NEAR(result.velocity.y(), 0.15, 0.05);
    EXPECT_NEAR(result.position.x(), 0.0, 0.05);
    EXPECT_LT(result.tilt, 0.2);
}

TEST_F(LocomotionTest, TrotsUpHillsOnAPatchFollowingIt) {
    // A 5% climb under 2 cm bumps a meter and a half apart, a hundred meters up.
    reset([](const Eigen::Vector2d &point) -> Result<f64, std::string> {
        const f64 height =
            100.0 + 0.05 * point.x() +
            0.02 * std::sin(2.0 * EIGEN_PI * point.x() / 1.5) * std::cos(2.0 * EIGEN_PI * point.y() / 2.0);
        return Ok(height);
    });
    const Walk result = start({GaitKind::Trot, Eigen::Vector2d(0.3, 0.0), 0.0}, 5.0);
    ASSERT_TRUE(result.finite);
    EXPECT_GT(result.position.x(), 1.2);
    EXPECT_GT(patch_->center().x(), 0.5) << "the patch follows the dog";
    EXPECT_LT(result.tilt, 0.3);
    EXPECT_GT(result.lowest, 0.1);
    EXPECT_EQ(dog_->locomotion().mpcFailures(), 0U) << dog_->locomotion().mpcError();
}

TEST_F(LocomotionTest, EveryGaitWalksForwardUpright) {
    for (const GaitKind gait : robotics::gait_kinds) {
        if (gait == GaitKind::Stand) {
            continue;
        }
        reset();
        const Walk result = start({gait, Eigen::Vector2d(0.2, 0.0), 0.0}, 3.0);
        const std::string name(robotics::gaitName(gait));
        ASSERT_TRUE(result.finite) << name;
        EXPECT_GT(result.position.x(), 0.4) << name;
        EXPECT_LT(std::abs(result.position.y()), 0.15) << name;
        EXPECT_LT(result.tilt, 0.5) << name;
        EXPECT_GT(result.lowest, 0.07) << name;
        EXPECT_EQ(dog_->locomotion().mpcFailures(), 0U) << name << ": " << dog_->locomotion().mpcError();
    }
}

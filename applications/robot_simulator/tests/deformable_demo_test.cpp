#include "demo_scenes.h"
#include "editor.h"

#include "asset/asset_service.h"
#include "backends/runtime.h"
#include "physics/physics_components.h"
#include "physics/physics_system.h"
#include "program/core/program_provider.h"
#include "world/name.h"
#include "world/schedule.h"
#include "world/transform_hierarchy.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

namespace vernon {
namespace {

using Rigid = utils::RigidTransform<f64, 3>;

class DeformableDemoTest : public ::testing::TestWithParam<DeformableDemo> {
protected:
    DeformableDemoTest() {
        world_.addDerivation<TransformHierarchy>();
        // Drawing needs a render device, so the ground here is `spawnGround`'s collider alone.
        const world::Entity ground = world_.create();
        EXPECT_TRUE(world_.emplace(ground, ParentFromLocal{world::Entity{}, Rigid{}}));
        EXPECT_TRUE(world_.emplace(
            ground,
            physics::Collider{geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()), {}}));
        scene_ = spawnDeformableDemo(world_, GetParam(), false);
    }

    void SetUp() override {
        asset::AssetServiceConfig config;
        config.addProvider<program::ProgramProvider>([]() -> Result<program::SharedProgramRuntime, std::string> {
            return Ok(backend::Runtime::programRuntimeState());
        });
        auto assets = asset::AssetService::init(std::move(config));
        ASSERT_TRUE(assets) << assets.unwrap_err();
        auto provider = asset::AssetService::provider<program::ProgramProvider>();
        ASSERT_TRUE(provider) << provider.unwrap_err();
        ASSERT_TRUE(provider.unwrap().get().mount(std::filesystem::path(VERNON_COOKED_ASSET_DIR) / "builtin"));
        auto added = schedule_.add<physics::PhysicsSystem>(world_, physics::PhysicsOptions{},
                                                           Duration{RobotControlSystem::step});
        ASSERT_TRUE(added) << added.unwrap_err();
    }

    void TearDown() override {
        schedule_.clear();
        asset::AssetService::destroy();
    }

    /// Steps the demo `seconds` on, failing on a particle that is not finite or below the ground.
    void run(f64 seconds) {
        const int steps = static_cast<int>(std::lround(seconds / RobotControlSystem::step));
        const auto start = std::chrono::steady_clock::now();
        for (int i = 0; i < steps; ++i) {
            auto ran = schedule_.run(Duration{RobotControlSystem::step});
            ASSERT_TRUE(ran) << ran.unwrap_err();
        }
        std::printf("%.3f ms per step\n",
                    std::chrono::duration<f64, std::milli>(std::chrono::steady_clock::now() - start).count() / steps);
        for (const auto &[deformable, material] : scene_.deformables) {
            for (const Eigen::Vector3d &point : particles(deformable)) {
                ASSERT_TRUE(point.allFinite()) << world::describe(deformable) << " is not finite";
                EXPECT_GT(point.z(), -5e-3) << world::describe(deformable) << " sank through the ground";
            }
        }
    }

    const std::vector<Eigen::Vector3d> &particles(world::Entity deformable) const {
        return world_.get<physics::DeformableState>(deformable)->get().positions;
    }

    /// The demo's part named `name`.
    world::Entity part(const std::string &name) const {
        for (const world::Entity entity : world_.sources<world::OwnedBy>(scene_.root)) {
            if (world_.get<world::Name>(entity)->get().value == name) {
                return entity;
            }
        }
        ADD_FAILURE() << "the demo has no " << name;
        return {};
    }

    Eigen::Vector3d position(world::Entity entity) const {
        return transformAs<Rigid>(world_.get<WorldFromLocal>(entity)->get().transform)
            .expect("a demo part keeps a rigid pose")
            .get()
            .translation();
    }

    world::World world_{world::WorldOptions{1}};
    DeformableScene scene_;
    // Declared after what its systems reach, so that it goes first.
    world::Schedule schedule_;
};

TEST_P(DeformableDemoTest, StepsWhatItMeets) {
    ASSERT_EQ(scene_.deformables.size(), 1U);
    const world::Entity deformable = scene_.deformables.front().first;
    // The hammock's box and ball still bounce in the cloth a second in.
    ASSERT_NO_FATAL_FAILURE(run(GetParam() == DeformableDemo::Hammock ? 1.5 : 0.5));
    const std::vector<Eigen::Vector3d> &points = particles(deformable);
    f64 low = std::numeric_limits<f64>::infinity();
    f64 mean = 0.0;
    for (const Eigen::Vector3d &point : points) {
        low = std::min(low, point.z());
        mean += point.z() / static_cast<f64>(points.size());
    }
    switch (GetParam()) {
    case DeformableDemo::Hammock:
        for (const std::string name : {"box", "ball"}) {
            const f64 height = position(part(name)).z();
            EXPECT_GT(height, 0.2) << "the cloth catches the " << name;
            EXPECT_LT(height, 0.45) << "the " << name << " lands in the cloth";
        }
        EXPECT_LT(low, 0.4 - 0.02) << "the cloth sags under its load";
        break;
    case DeformableDemo::StripCurtain:
        for (const Eigen::Vector3d &point : points) {
            EXPECT_NEAR(point.x(), 0.35, 0.03) << "a strip hangs off its rail";
        }
        EXPECT_GT(low, 0.04) << "the strips hang above the ground";
        break;
    case DeformableDemo::JellyCube:
        EXPECT_LT(mean, 0.2) << "the cube lands";
        break;
    case DeformableDemo::Cable: {
        EXPECT_LT(points.back().z(), 0.9) << "the free end falls";
        EXPECT_NEAR((points.front() - Eigen::Vector3d(0, 0, 1)).norm(), 0.0, 1e-6) << "the pinned end holds";
        f64 nearest = std::numeric_limits<f64>::infinity();
        for (const Eigen::Vector3d &point : points) {
            const Eigen::Vector3d off = point - Eigen::Vector3d(0.45, 0, 0.75);
            const f64 along = std::clamp(off.y(), -0.2, 0.2);
            nearest = std::min(nearest, (off - Eigen::Vector3d(0, along, 0)).norm());
        }
        EXPECT_GT(nearest, 0.03 - 2e-3) << "the cable stays out of the bar";
        EXPECT_LT(nearest, 0.03 + 0.02) << "the cable falls across the bar";
        break;
    }
    }
}

INSTANTIATE_TEST_SUITE_P(Demos, DeformableDemoTest,
                         ::testing::Values(DeformableDemo::Hammock, DeformableDemo::StripCurtain,
                                           DeformableDemo::JellyCube, DeformableDemo::Cable),
                         [](const ::testing::TestParamInfo<DeformableDemo> &info) {
                             switch (info.param) {
                             case DeformableDemo::Hammock:
                                 return std::string("Hammock");
                             case DeformableDemo::StripCurtain:
                                 return std::string("StripCurtain");
                             case DeformableDemo::JellyCube:
                                 return std::string("JellyCube");
                             case DeformableDemo::Cable:
                                 break;
                             }
                             return std::string("Cable");
                         });

} // namespace
} // namespace vernon

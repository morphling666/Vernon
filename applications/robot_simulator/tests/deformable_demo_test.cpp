#include "demo_scenes.h"
#include "editor.h"

#include "api/scene_file.h"
#include "app/asset_bootstrap.h"
#include "asset/asset_service.h"
#include "backends/device_runtime.h"
#include "backends/runtime.h"
#include "model/deformable_mesh.h"
#include "model/model_asset_providers.h"
#include "physics/physics_assets.h"
#include "physics/physics_components.h"
#include "physics/physics_system.h"
#include "program/core/program_provider.h"
#include "render/material/asset/material_provider.h"
#include "testing/common.h"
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
    void SetUp() override {
        asset::AssetServiceConfig config;
        ASSERT_TRUE(render::material::addMaterialAssetProviders(config));
        ASSERT_TRUE(addSceneAssetProviders(config));
        ASSERT_TRUE(physics::addPhysicsAssetProviders(config));
        config.addProvider<program::ProgramProvider>();
        config.mounts = engineBuiltinAssetRoots();
        auto assets = asset::AssetService::init(std::move(config));
        ASSERT_TRUE(assets) << assets.unwrap_err();

        world_.addDerivation<TransformHierarchy>();
        // Drawing the ground needs a render device, so the ground here is `spawnGround`'s collider alone.
        const world::Entity ground = world_.create();
        ASSERT_TRUE(world_.emplace(ground, ParentFromLocal{world::Entity{}, Rigid{}}));
        ASSERT_TRUE(world_.emplace(
            ground,
            physics::Collider{geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()), {}}));
        auto read = api::readSceneFile(world_, demoScene(GetParam()));
        ASSERT_TRUE(read) << read.unwrap_err();
        world_.each<physics::Deformable>(
            [&](world::Entity entity, const physics::Deformable &) { deformables_.push_back(entity); });
        world_.each<physics::Continuum>([&](world::Entity entity, const physics::Continuum &) { bed_ = entity; });

        auto added = schedule_.add<physics::PhysicsSystem>(world_, physics::PhysicsOptions{},
                                                           Duration{RobotControlSystem::step});
        ASSERT_TRUE(added) << added.unwrap_err();
        auto poses = schedule_.add<DeformablePoses>(world_);
        ASSERT_TRUE(poses) << poses.unwrap_err();
    }

    void TearDown() override {
        schedule_.clear();
        asset::AssetService::destroy();
    }

    /// Steps the demo `seconds` on, failing on a particle that is not finite or below the ground, or a renderer that
    /// does not draw its deformable's particles.
    void run(f64 seconds) {
        const int steps = static_cast<int>(std::lround(seconds / RobotControlSystem::step));
        const auto start = std::chrono::steady_clock::now();
        for (int i = 0; i < steps; ++i) {
            auto ran = schedule_.run(Duration{RobotControlSystem::step});
            ASSERT_TRUE(ran) << ran.unwrap_err();
        }
        std::printf("%.3f ms per step\n",
                    std::chrono::duration<f64, std::milli>(std::chrono::steady_clock::now() - start).count() / steps);
        for (const world::Entity deformable : deformables_) {
            for (const Eigen::Vector3d &point : particles(deformable)) {
                ASSERT_TRUE(point.allFinite()) << world::describe(deformable) << " is not finite";
                EXPECT_GT(point.z(), -5e-3) << world::describe(deformable) << " sank through the ground";
            }
            ASSERT_NO_FATAL_FAILURE(expectDrawn(deformable));
        }
        if (bed_.valid()) {
            auto state = world_.get<physics::ContinuumState>(bed_);
            ASSERT_TRUE(state) << "the sand bed never stepped";
            for (const Eigen::Vector3d &point : state->get().positions) {
                ASSERT_TRUE(point.allFinite()) << "the sand bed is not finite";
                EXPECT_GT(point.z(), -5e-3) << "the sand bed sank through the ground";
            }
        }
    }

    /// Each renderer `DeformedBy` the deformable draws its particles where they are now.
    void expectDrawn(world::Entity deformable) const {
        const std::vector<world::Entity> &parts = world_.sources<DeformedBy>(deformable);
        ASSERT_FALSE(parts.empty()) << world::describe(deformable) << " draws no renderer";
        const std::vector<Eigen::Vector3d> &points = particles(deformable);
        for (const world::Entity part : parts) {
            const Rigid world_from_part = transformAs<Rigid>(world_.get<WorldFromLocal>(part)->get().transform)
                                              .expect("a renderer keeps a rigid pose")
                                              .get();
            const auto pose = world_.get<Deformation>(part)->get().pose;
            ASSERT_EQ(pose->particles.size(), points.size());
            for (usize particle = 0; particle < points.size(); ++particle) {
                const Eigen::Vector3d drawn = world_from_part.mapPoint(pose->particles[particle].cast<f64>());
                ASSERT_LT((drawn - points[particle]).norm(), 1e-5) << world::describe(part) << " particle " << particle;
            }
        }
    }

    const std::vector<Eigen::Vector3d> &particles(world::Entity deformable) const {
        return world_.get<physics::DeformableState>(deformable)->get().positions;
    }

    /// The scene's free body named `name`.
    world::Entity body(const std::string &name) {
        world::Entity found;
        world_.each<world::Name, physics::RigidMotion>(
            [&](world::Entity entity, const world::Name &named, const physics::RigidMotion &) {
                if (named.value == name) {
                    found = entity;
                }
            });
        EXPECT_TRUE(found.valid()) << "the demo has no body " << name;
        return found;
    }

    Eigen::Vector3d position(world::Entity entity) const {
        return transformAs<Rigid>(world_.get<WorldFromLocal>(entity)->get().transform)
            .expect("a demo part keeps a rigid pose")
            .get()
            .translation();
    }

    world::World world_{world::WorldOptions{1}};
    std::vector<world::Entity> deformables_;
    world::Entity bed_;
    // Declared after what its systems reach, so that it goes first.
    world::Schedule schedule_;
};

TEST_P(DeformableDemoTest, StepsWhatItMeets) {
    if (GetParam() == DeformableDemo::SandBed) {
        ASSERT_TRUE(world_.alive(bed_)) << "the scene's prefab holds the bed";
        ASSERT_NO_FATAL_FAILURE(run(0.5));
        f64 high = -std::numeric_limits<f64>::infinity();
        for (const Eigen::Vector3d &point : world_.get<physics::ContinuumState>(bed_)->get().positions) {
            high = std::max(high, point.z());
        }
        EXPECT_LT(high, sand_depth + 0.02) << "the bed settles";
        return;
    }
    ASSERT_EQ(deformables_.size(), 1U);
    const world::Entity deformable = deformables_.front();
    // The canvas's stiffness-proportional damping is weak at the loaded sheet's few hertz, so the box and ball rebound
    // in it by about a centimetre for 3 s, and how they rebound changes with their contact meshes (e.g. the ball's
    // QuickHull triangulation); their heights are checked once the bodies hold still, to a few millimetres.
    std::vector<f64> settled;
    if (GetParam() == DeformableDemo::Hammock) {
        ASSERT_NO_FATAL_FAILURE(run(3.5));
        for (const std::string name : {"box", "ball"}) {
            settled.push_back(position(body(name)).z());
        }
    }
    ASSERT_NO_FATAL_FAILURE(run(0.5));
    const std::vector<Eigen::Vector3d> &points = particles(deformable);
    f64 low = std::numeric_limits<f64>::infinity();
    f64 high = -std::numeric_limits<f64>::infinity();
    f64 mean = 0.0;
    for (const Eigen::Vector3d &point : points) {
        low = std::min(low, point.z());
        high = std::max(high, point.z());
        mean += point.z() / static_cast<f64>(points.size());
    }
    switch (GetParam()) {
    case DeformableDemo::Hammock:
        for (usize k = 0; k < settled.size(); ++k) {
            const std::string name = k == 0 ? "box" : "ball";
            const world::Entity found = body(name);
            const Rigid pose = transformAs<Rigid>(world_.get<WorldFromLocal>(found)->get().transform)
                                   .expect("a demo part keeps a rigid pose")
                                   .get();
            const Eigen::Matrix3d rotation = pose.linear();
            const f64 reach = k == 0 ? 0.05 * rotation.row(2).cwiseAbs().sum() : 0.04;
            const f64 lowest = pose.translation().z() - reach;
            EXPECT_NEAR(pose.translation().z(), settled[k], 5e-3) << "the " << name << " comes to rest";
            EXPECT_GT(lowest, 0.2) << "the cloth catches the " << name;
            EXPECT_LT(lowest, 0.4) << "the " << name << " rests in the cloth, below its pinned edges";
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
    case DeformableDemo::Curtain:
        EXPECT_NEAR(high, 0.55, 1e-6) << "the top edge holds";
        EXPECT_LT(low, 0.55 - 0.25) << "the cloth hangs below it";
        EXPECT_GT(low, 0.2) << "the cloth hangs clear of the ground";
        break;
    case DeformableDemo::SandBed:
        break;
    }
}

INSTANTIATE_TEST_SUITE_P(Demos, DeformableDemoTest,
                         ::testing::Values(DeformableDemo::Hammock, DeformableDemo::StripCurtain,
                                           DeformableDemo::JellyCube, DeformableDemo::Cable, DeformableDemo::Curtain,
                                           DeformableDemo::SandBed),
                         [](const ::testing::TestParamInfo<DeformableDemo> &info) {
                             switch (info.param) {
                             case DeformableDemo::Hammock:
                                 return std::string("Hammock");
                             case DeformableDemo::StripCurtain:
                                 return std::string("StripCurtain");
                             case DeformableDemo::JellyCube:
                                 return std::string("JellyCube");
                             case DeformableDemo::Cable:
                                 return std::string("Cable");
                             case DeformableDemo::Curtain:
                                 return std::string("Curtain");
                             case DeformableDemo::SandBed:
                                 break;
                             }
                             return std::string("SandBed");
                         });

/// LittleDog of `spawnSandDog` standing on a bed of sand: by default the `DeformableDemo::SandBed` scene's. Spawning
/// the dog loads its render materials, so this runs in an application with a device.
class SandDogTest : public AppTestEnvironment {
protected:
    void SetUp() override {
        world_.addDerivation<TransformHierarchy>();
        const world::Entity ground = world_.create();
        ASSERT_TRUE(world_.emplace(ground, ParentFromLocal{world::Entity{}, Rigid{}}));
        ASSERT_TRUE(world_.emplace(
            ground,
            physics::Collider{geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()), {}}));
        ASSERT_NO_FATAL_FAILURE(placeBed());
        ASSERT_TRUE(world_.alive(bed_));
        physics::PhysicsOptions options;
        const backend::SharedDeviceRuntime graphics =
            backend::Runtime::initialized() ? backend::Runtime::graphicsDeviceRuntime() : nullptr;
        if (graphics != nullptr &&
            (graphics->backend() == VERNON_RUNTIME_VULKAN || graphics->backend() == VERNON_RUNTIME_DIRECTX12)) {
            options.continuum_device = backend::DeviceRole::Graphics;
        }
        auto added =
            schedule_.add<physics::PhysicsSystem>(world_, std::move(options), Duration{RobotControlSystem::step});
        ASSERT_TRUE(added) << added.unwrap_err();
        physics_ = &added.unwrap().get();
        auto control = schedule_.add<RobotControlSystem>(world_);
        ASSERT_TRUE(control) << control.unwrap_err();
        auto dog = spawnSandDog(world_);
        ASSERT_TRUE(dog) << dog.unwrap_err();
        dog_ = dog.unwrap().get();
        control.unwrap().get().add(std::move(dog).unwrap());
    }

    void TearDown() override { schedule_.clear(); }

    virtual void placeBed() {
        auto read = api::readSceneFile(world_, demoScene(DeformableDemo::SandBed));
        ASSERT_TRUE(read) << read.unwrap_err();
        world_.each<physics::Continuum>([&](world::Entity entity, const physics::Continuum &) { bed_ = entity; });
    }

    Result<Unit, std::string> stand(f64 seconds) {
        for (int i = 0; i < static_cast<int>(std::lround(seconds / RobotControlSystem::step)); ++i) {
            if (auto ran = schedule_.run(Duration{RobotControlSystem::step}); !ran) {
                return ran;
            }
        }
        return Ok(unit);
    }

    f64 lowestFoot() const {
        f64 lowest = std::numeric_limits<f64>::infinity();
        for (const robotics::LegState &leg : dog_->state().legs) {
            lowest = std::min(lowest, leg.foot.z() - sand_foot_radius);
        }
        return lowest;
    }

    void standsOnTheSand() {
        auto settled = stand(1.0);
        ASSERT_TRUE(settled) << settled.unwrap_err();
        const f64 settled_foot = lowestFoot();
        const auto start = std::chrono::steady_clock::now();
        auto held = stand(1.0);
        ASSERT_TRUE(held) << held.unwrap_err();
        const f64 elapsed = std::chrono::duration<f64, std::milli>(std::chrono::steady_clock::now() - start).count();
        const robotics::QuadrupedState state = dog_->state();
        const physics::ContinuumState &sand = world_.get<physics::ContinuumState>(bed_)->get();
        const auto stats = physics_->continuumPools()->stats();
        ASSERT_TRUE(stats) << stats.unwrap_err();
        std::printf("[ measure ] %zu points, %.2f ms per %.0f ms step, %u Newton iterations, %u contacts\n",
                    sand.positions.size(), elapsed * RobotControlSystem::step, RobotControlSystem::step * 1e3,
                    stats.unwrap().iterations, stats.unwrap().contacts);
        EXPECT_GT(lowestFoot(), sand_depth / 2.0) << "the sand carries the feet well clear of the floor";
        EXPECT_LT(settled_foot - lowestFoot(), 0.003) << "the feet stop sinking once they settle";
        EXPECT_GT(state.position.z(), sand_depth + 0.05) << "the dog stands on the sand";
        EXPECT_GT(state.rotation(2, 2), 0.95) << "the dog stays upright";
        EXPECT_FALSE(sand.colliders.empty()) << "the feet press the sand";
        for (const Eigen::Vector3d &point : sand.positions) {
            ASSERT_TRUE(point.allFinite()) << "the sand is not finite";
        }
    }

    world::World world_{world::WorldOptions{1}};
    world::Entity bed_;
    robotics::Quadruped *dog_{};
    physics::PhysicsSystem *physics_{};
    world::Schedule schedule_;
};

TEST_F(SandDogTest, LittleDogStandsOnTheSand) {
    // On the explicit bed the feet kept sinking to the floor and the dog tipped over 1.3 s in. On this one its feet
    // settle about 3 cm into the sand within 0.25 s and hold there, as test_continuum.py's dog does on the same bed.
    standsOnTheSand();
}

/// The dog on a robot-local bed following its body: 32 x 24 x 8 cells of the default grid's 1.5 cm pitch, a quarter
/// of the scene's bed, its bottom points on the floor so that it starts at rest. Its walls stand for the sand beyond.
class FollowedSandDogTest : public SandDogTest {
protected:
    void SetUp() override {
        SandDogTest::SetUp();
        const auto trunk = dog_->part(robotics::littleDog().body);
        ASSERT_TRUE(trunk);
        physics::Continuum followed = world_.get<physics::Continuum>(bed_)->get();
        followed.follow = *trunk;
        ASSERT_TRUE(world_.set(bed_, std::move(followed)));
    }

    void placeBed() override {
        constexpr f64 pitch = 0.015;
        bed_ = world_.create();
        ASSERT_TRUE(world_.emplace(
            bed_, ParentFromLocal{world::Entity{}, Rigid::from(utils::Rotation<f64, 3>{},
                                                               Eigen::Vector3d(0.0, 0.0, (sand_depth - pitch) / 2.0))
                                                       .unwrap()}));
        const geometry::Box3f box(Eigen::Vector3f(0.48F, 0.36F, static_cast<f32>(sand_depth)));
        ASSERT_TRUE(world_.emplace(
            bed_, physics::Continuum{box, asset::AssetId("physics/materials/sand"), Eigen::Vector3d::Zero(), true}));
    }
};

TEST_F(FollowedSandDogTest, LittleDogStandsOnASmallBedThatFollowsIt) {
    standsOnTheSand();
    EXPECT_EQ(world_.get<physics::ContinuumState>(bed_)->get().positions.size(), 32U * 24U * 8U);
}

} // namespace
} // namespace vernon

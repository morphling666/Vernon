#include "demo_scenes.h"
#include "editor.h"

#include "asset/asset_service.h"
#include "backends/runtime.h"
#include "physics/articulation.h"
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
#include <vector>

namespace vernon {
namespace {

using Rigid = utils::RigidTransform<f64, 3>;

/// One kind of body's fastest vertical speed, its lowest origin and its kinetic energy.
struct Extremes {
    f64 vertical{0.0};
    f64 height{std::numeric_limits<f64>::infinity()};
    f64 energy{0.0};
    bool finite{true};

    void add(f64 vertical_speed, f64 body_height, f64 body_energy) {
        finite = finite && std::isfinite(vertical_speed) && std::isfinite(body_height) && std::isfinite(body_energy);
        vertical = std::max(vertical, std::abs(vertical_speed));
        height = std::min(height, body_height);
        energy += body_energy;
    }
};

class BodyDropTest : public ::testing::Test {
protected:
    BodyDropTest() {
        world_.addDerivation<TransformHierarchy>();
        // Drawing needs a render device, so the ground here is `spawnGround`'s collider alone.
        const world::Entity ground = world_.create();
        EXPECT_TRUE(world_.emplace(ground, ParentFromLocal{world::Entity{}, Rigid{}}));
        EXPECT_TRUE(world_.emplace(
            ground,
            physics::Collider{geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()), {}}));
        drop_ = spawnBodyDrop(world_, false);
    }

    void SetUp() override {
        // The physics loads its CPU step through the asset service; the other cooked programs need a graphics runtime.
        asset::AssetServiceConfig config;
        config.addProvider<program::ProgramProvider>([]() -> Result<program::SharedProgramRuntime, std::string> {
            return Ok(backend::Runtime::programRuntimeState());
        });
        auto assets = asset::AssetService::init(std::move(config));
        ASSERT_TRUE(assets) << assets.unwrap_err();
        auto provider = asset::AssetService::provider<program::ProgramProvider>();
        ASSERT_TRUE(provider) << provider.unwrap_err();
        const std::filesystem::path cooked(VERNON_COOKED_ASSET_DIR);
        ASSERT_TRUE(provider.unwrap().get().mount(cooked / "builtin" / "programs" / "physics" / "world"));
        auto added = schedule_.add<physics::PhysicsSystem>(world_, physics::PhysicsOptions{},
                                                           Duration{RobotControlSystem::step});
        ASSERT_TRUE(added) << added.unwrap_err();
    }

    void TearDown() override {
        schedule_.clear();
        asset::AssetService::destroy();
    }

    void step() {
        const auto start = std::chrono::steady_clock::now();
        auto ran = schedule_.run(Duration{RobotControlSystem::step});
        ASSERT_TRUE(ran) << ran.unwrap_err();
        step_ms_ += std::chrono::duration<f64, std::milli>(std::chrono::steady_clock::now() - start).count();
    }

    const Rigid &worldPose(world::Entity body) const {
        return transformAs<Rigid>(world_.get<WorldFromLocal>(body)->get().transform)
            .expect("a body keeps a rigid pose")
            .get();
    }

    Extremes rigid() const {
        Extremes extremes;
        for (const world::Entity body : drop_.rigid_bodies) {
            const physics::RigidMotion &motion = world_.get<physics::RigidMotion>(body)->get();
            const physics::BodyInertia &inertia = world_.get<physics::BodyInertia>(body)->get();
            const Eigen::Matrix3d rotation = worldPose(body).linear();
            const Eigen::Vector3d spin = rotation.transpose() * motion.angular_velocity;
            extremes.add(motion.linear_velocity.z(), worldPose(body).translation().z(),
                         0.5 * inertia.mass * motion.linear_velocity.squaredNorm() +
                             0.5 * spin.dot(inertia.rotational * spin));
        }
        return extremes;
    }

    Extremes particles() const {
        Extremes extremes;
        for (const world::Entity body : drop_.particles) {
            const Eigen::Vector3d &velocity = world_.get<physics::PointMotion>(body)->get().velocity;
            extremes.add(velocity.z(), worldPose(body).translation().z(),
                         0.5 * world_.get<physics::BodyInertia>(body)->get().mass * velocity.squaredNorm());
        }
        return extremes;
    }

    /// An articulation's energy is told by its generalized speed alone; its links' vertical speeds by their motion
    /// between reports.
    Extremes articulations() const {
        Extremes extremes;
        for (const world::Entity root : drop_.articulations) {
            const physics::Articulation &state = world_.get<physics::Articulation>(root)->get();
            for (usize link = 1; link < state.links.size(); ++link) {
                extremes.add(0.0, worldPose(state.links[link]).translation().z(),
                             link == 1 ? state.v.squaredNorm() : 0.0);
            }
        }
        return extremes;
    }

    world::World world_{world::WorldOptions{1}};
    BodyDrop drop_;
    f64 step_ms_{0.0};
    // Declared after what its systems reach, so that it goes first.
    world::Schedule schedule_;
};

/// The solver must keep each kind of body on the plane: nothing sinks, nothing bounces once landed, the pile only loses
/// energy, and rolling and spinning friction bring every body to rest, where a free body sleeps; an articulation never
/// sleeps, so it only stills.
TEST_F(BodyDropTest, EveryKindOfBodyLandsOnThePlaneAndStaysThere) {
    ASSERT_EQ(drop_.rigid_bodies.size(), 72U);
    ASSERT_EQ(drop_.particles.size(), 100U);
    ASSERT_EQ(drop_.articulations.size(), 5U);

    constexpr f64 time_step = RobotControlSystem::step;
    constexpr int steps_per_report = 250;
    constexpr int reports = 24;
    // Every body has landed by then; toppling bodies still fall and rise a little until `settled_report`.
    constexpr int landed_report = 12;
    constexpr int settled_report = 18;
    std::printf("%6s %7s | %-26s | %-26s | %-15s\n", "time", "ms/step", "rigid |vz| low energy",
                "particle |vz| low energy", "articulated low |v|^2");
    f64 landed_energy = 0.0;
    std::vector<f64> link_heights;
    for (int report = 1; report <= reports; ++report) {
        step_ms_ = 0.0;
        for (int i = 0; i < steps_per_report; ++i) {
            ASSERT_NO_FATAL_FAILURE(step());
        }
        const Extremes r = rigid();
        const Extremes p = particles();
        const Extremes a = articulations();
        std::printf("%5.2fs %7.3f | %7.4f %8.4f %9.5f | %7.4f %8.4f %9.6f | %7.4f %8.5f\n",
                    report * steps_per_report * time_step, step_ms_ / steps_per_report, r.vertical, r.height, r.energy,
                    p.vertical, p.height, p.energy, a.height, a.energy);
        ASSERT_TRUE(r.finite && p.finite && a.finite) << "a body's state is not finite";
        EXPECT_GT(r.height, -1e-3) << "a rigid body sank through the plane";
        EXPECT_GT(p.height, 0.04 - 5e-3) << "a particle sank through the plane";
        EXPECT_GT(a.height, -1e-3) << "a link sank through the plane";

        std::vector<f64> heights;
        for (const world::Entity root : drop_.articulations) {
            const physics::Articulation &state = world_.get<physics::Articulation>(root)->get();
            for (usize link = 1; link < state.links.size(); ++link) {
                heights.push_back(worldPose(state.links[link]).translation().z());
            }
        }
        if (report > settled_report) {
            EXPECT_LT(r.vertical, 0.01) << "a rigid body bounces at " << report * steps_per_report * time_step << "s";
            EXPECT_LT(p.vertical, 0.01) << "a particle bounces at " << report * steps_per_report * time_step << "s";
            for (usize i = 0; i < heights.size(); ++i) {
                EXPECT_NEAR(heights[i], link_heights[i], 0.005) << "a link bounces";
            }
        }
        if (report == reports) {
            EXPECT_LT(a.energy, 1e-3) << "an articulation keeps moving";
        }
        if (report > landed_report) {
            EXPECT_LE(r.energy + p.energy, landed_energy * 1.05 + 1e-4) << "the pile gains energy";
        }
        if (report == landed_report) {
            landed_energy = r.energy + p.energy;
        }
        link_heights = std::move(heights);
    }
    std::vector<world::Entity> bodies = drop_.rigid_bodies;
    bodies.insert(bodies.end(), drop_.particles.begin(), drop_.particles.end());
    std::string awake;
    for (const world::Entity body : bodies) {
        const auto rest = world_.get<physics::Rest>(body);
        if (!rest || rest->get().still_for < physics::rest_time) {
            awake += " " + world_.get<world::Name>(body)->get().value;
        }
    }
    EXPECT_TRUE(awake.empty()) << "these bodies never came to rest:" << awake;
}

} // namespace
} // namespace vernon

#include "asset/asset_service.h"
#include "backends/runtime.h"
#include "env.h"
#include "geometry/algorithm/quick_hull.h"
#include "geometry/surface_mesh/shapes.h"
#include "physics/physics_system.h"
#include "program/core/program_provider.h"
#include "utils/file_io.h"
#include "world/name.h"
#include "world/transform_hierarchy.h"

#include <Eigen/Geometry>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <set>

#if defined(VERNON_PHYSICS_COOKED_ASSETS)

namespace vernon {
namespace physics {
namespace {

using world::Entity;
using Rotation = utils::Rotation<f64, 3>;
using Rigid = utils::RigidTransform<f64, 3>;

/// Where a test steps: the CPU's f64 tiers or a graphics or compute device's f32 ones. `exact` bounds what both engines
/// compute to rounding, which f32 widens.
struct TestDevice {
    std::string name;
    backend::DeviceRole device;
    backend::DeviceBackend backend;
    std::string root;
    f64 exact;
};

void PrintTo(const TestDevice &device, std::ostream *out) { *out << device.name; }

std::vector<TestDevice> testDevices() {
    std::vector<TestDevice> devices{{"Cpu", backend::DeviceRole::Host, backend::DeviceBackend::Cpu, "builtin", 1e-12}};
#if defined(VERNON_COOKS_VULKAN_PROGRAMS)
    devices.push_back(
        {"Vulkan", backend::DeviceRole::Graphics, backend::DeviceBackend::Vulkan, "vulkan/builtin", 2e-5});
#endif
#if defined(VERNON_COOKS_DIRECTX_PROGRAMS)
    devices.push_back(
        {"DirectX", backend::DeviceRole::Graphics, backend::DeviceBackend::DirectX, "directx/builtin", 2e-5});
#endif
#if defined(VERNON_COOKS_METAL_PROGRAMS)
    devices.push_back({"Metal", backend::DeviceRole::Graphics, backend::DeviceBackend::Metal, "metal/builtin", 2e-5});
#endif
#if defined(VERNON_HAS_CUDA_RUNTIME)
    devices.push_back({"Cuda", backend::DeviceRole::Compute, backend::DeviceBackend::Cuda, "cuda/builtin", 2e-5});
#endif
    return devices;
}

class PhysicsSystemTest : public ::testing::TestWithParam<TestDevice> {
protected:
    PhysicsSystemTest() { world_.addDerivation<TransformHierarchy>(); }

    void SetUp() override {
        const TestDevice &device = GetParam();
        if (device.device == backend::DeviceRole::Graphics) {
            backend::DevicePreference preference = backend::devicePreference();
            preference.backend = device.backend;
            auto initialized = backend::Runtime::initialize(preference);
            ASSERT_TRUE(initialized) << initialized.unwrap_err();
        }
        const std::filesystem::path cooked(VERNON_PHYSICS_COOKED_ASSETS);
        asset::AssetServiceConfig config;
        config.addProvider<program::ProgramProvider>();
        ASSERT_TRUE(addPhysicsAssetProviders(config));
        config.mounts = {vernon_base_dir + "assets/builtin/", cooked / "builtin_models"};
        ASSERT_TRUE(asset::AssetService::init(std::move(config)));
        auto provider = asset::AssetService::provider<program::ProgramProvider>();
        ASSERT_TRUE(provider) << provider.unwrap_err();
        ASSERT_TRUE(provider.unwrap().get().mount(cooked / device.root));
        PhysicsOptions options;
        options.device = device.device;
        options.deformable_device = device.device;
        options.tier_file = cooked / "builtin" / "physics" / "world_tiers.json";
        options.deformable_tiers = cooked / "builtin" / "physics" / "deformables";
        options.continuum_device = device.device;
        options.continuum_tiers = cooked / "builtin" / "physics" / "continuum";
        options_ = options;
        auto added = schedule_->add<PhysicsSystem>(world_, options);
        ASSERT_TRUE(added) << added.unwrap_err();
        system_ = &added.unwrap().get();
    }

    void TearDown() override {
        schedule_.reset();
        asset::AssetService::destroy();
        if (backend::Runtime::initialized()) {
            backend::Runtime::shutdown();
        }
    }

    f64 exact() const { return GetParam().exact; }

    Entity place(const Eigen::Vector3d &position, Entity parent = {}) {
        const Entity entity = scene_->create();
        EXPECT_TRUE(scene_->emplace(entity, ParentFromLocal{parent, Rigid::from(Rotation{}, position).unwrap()}));
        return entity;
    }

    Entity rigidBody(const Eigen::Vector3d &position, f64 mass = 1.0) {
        const Entity body = place(position);
        EXPECT_TRUE(scene_->emplace(body, BodyInertia{mass, Eigen::Matrix3d::Identity() * mass * 0.1}));
        EXPECT_TRUE(scene_->emplace(body, RigidMotion{}));
        return body;
    }

    Entity particle(const Eigen::Vector3d &position, f64 mass = 1.0) {
        const Entity body = place(position);
        EXPECT_TRUE(scene_->emplace(body, BodyInertia{mass}));
        EXPECT_TRUE(scene_->emplace(body, PointMotion{}));
        return body;
    }

    void collide(Entity entity, ColliderShape shape, ContactMaterial material = {}) {
        EXPECT_TRUE(scene_->emplace(entity, Collider{std::move(shape), material}));
    }

    Entity ground(ContactMaterial material = {}) {
        const Entity entity = place(Eigen::Vector3d(0.0, 0.0, -0.5));
        collide(entity, geometry::Box3f(Eigen::Vector3f(10.0f, 10.0f, 1.0f)), material);
        return entity;
    }

    const Rigid &pose(Entity entity) const {
        return transformAs<Rigid>(world_.get<ParentFromLocal>(entity)->get().transform)
            .expect("a body keeps a rigid pose")
            .get();
    }

    const RigidMotion &motion(Entity entity) const { return world_.get<RigidMotion>(entity)->get(); }

    Result<Unit, std::string> tryStep(f64 time_step) {
        if (time_step != step_) {
            if (auto set = schedule_->setFixedStep(*system_, Duration{time_step}); !set) {
                return set;
            }
            step_ = time_step;
        }
        return schedule_->run(Duration{time_step});
    }

    void step(f64 time_step) {
        const auto ran = tryStep(time_step);
        ASSERT_TRUE(ran) << ran.unwrap_err();
        const auto valid = system_->rows().validate();
        ASSERT_TRUE(valid) << valid.unwrap_err();
        for (const TreeRows &trees : system_->treeRows()) {
            const auto held = trees.validate();
            ASSERT_TRUE(held) << held.unwrap_err();
        }
    }

    Entity joint(Entity parent, const std::string &name, kinematics::JointParam param, JointDynamics dynamics = {},
                 const Eigen::Vector3d &position = Eigen::Vector3d::Zero()) {
        const Entity entity = place(position, parent);
        EXPECT_TRUE(scene_->emplace(entity, world::Name{name}));
        EXPECT_TRUE(scene_->emplace(entity, Joint{std::move(param), dynamics}));
        return entity;
    }

    Entity link(Entity parent, const std::string &name, BodyInertia inertia,
                const Eigen::Vector3d &position = Eigen::Vector3d::Zero()) {
        const Entity entity = place(position, parent);
        EXPECT_TRUE(scene_->emplace(entity, world::Name{name}));
        EXPECT_TRUE(scene_->emplace(entity, std::move(inertia)));
        return entity;
    }

    const Articulation &articulation(Entity root) const { return world_.get<Articulation>(root)->get(); }

    /// The cooked deformable `part` of the prefab `prefab` (assets/builtin/physics/prefabs) of canvas, as the prefab's
    /// spawn makes it, at `position` and held by `attachments`.
    Entity deformable(const std::string &prefab, const std::string &part, std::vector<DeformableAttachment> attachments,
                      const Eigen::Vector3d &position = Eigen::Vector3d::Zero()) {
        const Entity entity = place(position);
        Deformable made;
        made.derivation = asset::AssetId("physics/prefabs/" + prefab + "/derived/" + part);
        made.material = asset::AssetId("physics/materials/canvas");
        made.drag = 1.0;
        EXPECT_TRUE(scene_->emplace(entity, std::move(made)));
        EXPECT_TRUE(scene_->emplace(entity, DeformableAttachments{std::move(attachments)}));
        return entity;
    }

    /// The hammock prefab's sheet held along its four edges.
    Entity hammock() {
        return deformable("hammock", "sheet",
                          {{"west", {-0.3, -0.3, 0.0}, {-0.3, 0.3, 0.0}, {}, 0.0},
                           {"east", {0.3, -0.3, 0.0}, {0.3, 0.3, 0.0}, {}, 0.0},
                           {"south", {-0.3, -0.3, 0.0}, {0.3, -0.3, 0.0}, {}, 0.0},
                           {"north", {-0.3, 0.3, 0.0}, {0.3, 0.3, 0.0}, {}, 0.0}});
    }

    /// What has a closed form, the rows' step matches to its solver's tolerance.
    f64 solved() const { return GetParam().device == backend::DeviceRole::Host ? 1e-9 : 1e-4; }

    /// A scene a Schedule stepped alone, and the entities its build returned, which name the same in `world_`.
    struct Alone {
        std::unique_ptr<world::World> world;
        std::vector<Entity> made;
    };

    /// Builds `build`'s scene into a world a Schedule steps alone `steps` times by `dt`, and into `world_`, which the
    /// System holds on the device over as many steps and then releases.
    Alone stepHeldAndAlone(const std::function<std::vector<Entity>()> &build, f64 dt, int steps) {
        Alone alone{std::make_unique<world::World>(world::WorldOptions{1}), {}};
        alone.world->addDerivation<TransformHierarchy>();
        scene_ = alone.world.get();
        alone.made = build();
        scene_ = &world_;
        EXPECT_EQ(build(), alone.made);
        world::Schedule schedule;
        auto added = schedule.add<PhysicsSystem>(*alone.world, options_);
        EXPECT_TRUE(added) << added.unwrap_err();
        if (!added) {
            return alone;
        }
        EXPECT_TRUE(schedule.setFixedStep(added.unwrap().get(), Duration{dt}));
        for (int i = 0; i < steps; ++i) {
            const auto ran = schedule.run(Duration{dt});
            EXPECT_TRUE(ran) << ran.unwrap_err();
        }
        PhysicsSystem::Context access(world_);
        const auto held = system_->hold(access, dt);
        EXPECT_TRUE(held) << held.unwrap_err();
        for (int i = 0; held && i < steps; ++i) {
            const auto advanced = system_->advance(access);
            EXPECT_TRUE(advanced) << advanced.unwrap_err();
        }
        const auto released = system_->release(access);
        EXPECT_TRUE(released) << released.unwrap_err();
        return alone;
    }

    world::World world_{world::WorldOptions{1}};
    /// The world the helpers build in.
    world::World *scene_{&world_};
    std::unique_ptr<world::Schedule> schedule_ = std::make_unique<world::Schedule>();
    PhysicsSystem *system_{nullptr};
    PhysicsOptions options_;
    f64 step_{0.0};
};

TEST_P(PhysicsSystemTest, AFreeBodyFallsUnderGravityAndItsForceActsForOneStep) {
    const Entity body = rigidBody(Eigen::Vector3d(0.0, 0.0, 10.0), 2.0);
    world_.write<RigidMotion>(body)->get().force = Eigen::Vector3d(4.0, 0.0, 0.0);
    const f64 dt = 0.1;

    step(dt);
    EXPECT_NEAR(motion(body).linear_velocity.z(), -gravity_acc * dt, exact());
    EXPECT_NEAR(motion(body).linear_velocity.x(), 2.0 * dt, exact());
    EXPECT_TRUE(motion(body).force.isZero());
    EXPECT_NEAR(pose(body).translation().z(), 10.0 - gravity_acc * dt * dt, 10.0 * exact());
    ASSERT_TRUE(system_->tier());
    EXPECT_EQ(system_->tier()->bodies, 16U);

    step(dt);
    EXPECT_NEAR(motion(body).linear_velocity.x(), 2.0 * dt, exact());
}

TEST_P(PhysicsSystemTest, AParticleFallsUnderGravityKeepingItsOrientation) {
    const Rotation tilted =
        Rotation::from(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX()).toRotationMatrix()).unwrap();
    const Entity body = particle(Eigen::Vector3d(1.0, 2.0, 3.0));
    ASSERT_TRUE(world_.set(body, ParentFromLocal{{}, Rigid::from(tilted, Eigen::Vector3d(1.0, 2.0, 3.0)).unwrap()}));
    const f64 dt = 0.05;

    step(dt);
    EXPECT_NEAR(world_.get<PointMotion>(body)->get().velocity.z(), -gravity_acc * dt, exact());
    EXPECT_NEAR(pose(body).translation().z(), 3.0 - gravity_acc * dt * dt, 10.0 * exact());
    EXPECT_TRUE(pose(body).linear().isApprox(tilted.matrix(), 10.0 * exact()));
}

TEST_P(PhysicsSystemTest, ASpinningBodyTurnsAboutItsAngularVelocity) {
    const Entity body = rigidBody(Eigen::Vector3d::Zero());
    world_.write<RigidMotion>(body)->get().angular_velocity = Eigen::Vector3d(0.0, 0.0, 1.0);

    for (int i = 0; i < 100; ++i) {
        step(0.01);
    }
    const Eigen::Matrix3d turned = Eigen::AngleAxisd(1.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    EXPECT_TRUE(pose(body).linear().isApprox(turned, 1e-3)) << pose(body).linear();
    EXPECT_TRUE(motion(body).angular_velocity.isApprox(Eigen::Vector3d::UnitZ(), 10.0 * exact()));
}

TEST_P(PhysicsSystemTest, ABodyTurnsAboutItsCenterOfMassAwayFromItsOrigin) {
    const Entity body = rigidBody(Eigen::Vector3d(0.0, 0.0, 10.0));
    world_.write<BodyInertia>(body)->get().center = Eigen::Vector3d(1.0, 0.0, 0.0);
    world_.write<RigidMotion>(body)->get().angular_velocity = Eigen::Vector3d(0.0, 0.0, 1.0);

    for (int i = 0; i < 100; ++i) {
        step(0.01);
    }
    // The center of mass falls straight down while the origin circles it. The pools step the origin along its tangent,
    // which drifts the center by (w h)^2 r / 2 a step, half a centimeter here.
    const Eigen::Vector3d center = pose(body).mapPoint(Eigen::Vector3d(1.0, 0.0, 0.0));
    EXPECT_NEAR(center.x(), 1.0, 1e-2);
    EXPECT_NEAR(center.y(), 0.0, 1e-2);
    EXPECT_NEAR(motion(body).linear_velocity.x(), 0.0, 1e-2);
    EXPECT_NEAR(motion(body).linear_velocity.y(), 0.0, 1e-2);
    EXPECT_NEAR(motion(body).linear_velocity.z(), -gravity_acc, 1e-4);
}

TEST_P(PhysicsSystemTest, ABallComesToRestOnStaticGround) {
    ground();
    const Entity ball = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.7));
    collide(ball, geometry::Sphere3f(0.5f));

    for (int i = 0; i < 200; ++i) {
        step(0.01);
    }
    EXPECT_NEAR(pose(ball).translation().z(), 0.5, 0.02);
    EXPECT_LT(motion(ball).linear_velocity.norm(), 0.1);
}

TEST_P(PhysicsSystemTest, AParticleWithAChildColliderRestsOnTheGround) {
    ground();
    const Entity body = particle(Eigen::Vector3d(0.0, 0.0, 1.0));
    world_.write<BodyInertia>(body)->get().center = Eigen::Vector3d(0.0, 0.0, 0.25);
    collide(place(Eigen::Vector3d(0.0, 0.0, 0.25), body), geometry::Sphere3f(0.25f));

    for (int i = 0; i < 200; ++i) {
        step(0.01);
    }
    EXPECT_NEAR(pose(body).translation().z(), 0.0, 0.02);
    EXPECT_LT(world_.get<PointMotion>(body)->get().velocity.norm(), 0.1);
    EXPECT_TRUE(pose(body).linear().isIdentity(0.0));
}

/// Drops a unit cube 1 cm onto `ground` and lets it settle: it must come to rest flat on its face, not rock on a
/// corner.
class RestingBoxTest : public PhysicsSystemTest {
protected:
    void expectRestsFlat(ColliderShape surface, const Eigen::Vector3d &ground_at, ColliderShape shape,
                         f64 rest_height) {
        collide(place(ground_at), std::move(surface));
        const Entity box = rigidBody(Eigen::Vector3d(0.0, 0.0, rest_height + 0.01));
        world_.write<BodyInertia>(box)->get().rotational = Eigen::Matrix3d::Identity() / 6.0;
        collide(box, std::move(shape));
        for (int i = 0; i < 200; ++i) {
            step(0.01);
        }
        EXPECT_NEAR(pose(box).translation().z(), rest_height, 0.01);
        EXPECT_TRUE(pose(box).linear().isApprox(Eigen::Matrix3d::Identity(), 1e-3)) << pose(box).linear();
        EXPECT_LT(motion(box).linear_velocity.norm(), 0.05);
        EXPECT_LT(motion(box).angular_velocity.norm(), 0.05);
    }
};

TEST_P(RestingBoxTest, OnABox) {
    expectRestsFlat(geometry::Box3f(Eigen::Vector3f(10.0f, 10.0f, 1.0f)), Eigen::Vector3d(0.0, 0.0, -0.5),
                    geometry::Box3f(Eigen::Vector3f::Ones()), 0.5);
}

TEST_P(RestingBoxTest, OnAPlane) {
    expectRestsFlat(geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()),
                    Eigen::Vector3d::Zero(), geometry::Box3f(Eigen::Vector3f::Ones()), 0.5);
}

TEST_P(RestingBoxTest, OnAHeightmapAcrossItsCells) {
    expectRestsFlat(geometry::Heightmapf(Eigen::MatrixXf::Zero(21, 21), Eigen::Vector2f::Constant(0.25f)),
                    Eigen::Vector3d(0.1, 0.05, 0.0), geometry::Box3f(Eigen::Vector3f::Ones()), 0.5);
}

TEST_P(RestingBoxTest, OnATriangleMesh) {
    std::vector<Eigen::Vector3f> positions;
    std::vector<geometry::PointIndex> corners;
    for (int row = 0; row <= 4; ++row) {
        for (int col = 0; col <= 4; ++col) {
            positions.emplace_back(static_cast<f32>(col) - 2.0f, static_cast<f32>(row) - 2.0f, 0.0f);
        }
    }
    for (u32 row = 0; row < 4; ++row) {
        for (u32 col = 0; col < 4; ++col) {
            const u32 corner = (row * 5) + col;
            for (const u32 point : {corner, corner + 1, corner + 6, corner + 5}) {
                corners.emplace_back(point);
            }
        }
    }
    auto mesh = geometry::SurfaceMesh::fromPolygons(positions, std::vector<u32>(16, 4), corners);
    ASSERT_TRUE(mesh);
    expectRestsFlat(geometry::TriangleMeshf(std::move(mesh).unwrap()), Eigen::Vector3d(0.3, 0.2, 0.0),
                    geometry::Box3f(Eigen::Vector3f::Ones()), 0.5);
}

TEST_P(RestingBoxTest, AHullCubeOnAPlane) {
    std::vector<Eigen::Vector3d> points;
    for (int corner = 0; corner < 8; ++corner) {
        points.emplace_back((corner & 1) != 0 ? 0.5 : -0.5, (corner & 2) != 0 ? 0.5 : -0.5,
                            (corner & 4) != 0 ? 0.5 : -0.5);
    }
    expectRestsFlat(geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()),
                    Eigen::Vector3d::Zero(), geometry::ConvexHullf(geometry::QuickHull(points).generate()), 0.5);
}

TEST_P(RestingBoxTest, ACylinderStandsOnItsCap) {
    expectRestsFlat(geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()),
                    Eigen::Vector3d::Zero(), geometry::Cylinderf(1.0f, 0.4f), 0.5);
}

geometry::SdfShape sdfBox(const Eigen::Vector3f &size) {
    return geometry::SdfShape::cook(geometry::boxMesh(size), 32).expect("a box's signed distance shape");
}

TEST_P(RestingBoxTest, AnSdfCubeOnAPlane) {
    expectRestsFlat(geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()),
                    Eigen::Vector3d::Zero(), sdfBox(Eigen::Vector3f::Ones()), 0.5);
}

TEST_P(RestingBoxTest, OnAStaticSdfSlab) {
    expectRestsFlat(sdfBox(Eigen::Vector3f(4.0f, 4.0f, 1.0f)), Eigen::Vector3d(0.1, 0.05, -0.5),
                    geometry::Box3f(Eigen::Vector3f::Ones()), 0.5);
}

TEST_P(PhysicsSystemTest, AHydroelasticCubeSinksUntilItsPatchCarriesItsWeight) {
    ContactMaterial sponge;
    sponge.hydroelastic_modulus = 100.0;
    sponge.hydroelastic_thickness = 0.01;
    sponge.hydroelastic_dissipation = 0.05;
    collide(place(Eigen::Vector3d::Zero()), geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()),
            sponge);
    const Entity cube = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.5));
    world_.write<BodyInertia>(cube)->get().rotational = Eigen::Matrix3d::Identity() / 6.0;
    collide(cube, sdfBox(Eigen::Vector3f::Ones()), sponge);

    for (int i = 0; i < 200; ++i) {
        step(0.01);
    }
    // Equal pressure slopes balance halfway down, so the face's patch is as stiff as its area times half the slope.
    // The field rounds the face's edges over a cell, which softens the patch by about half a cell over the face.
    const f64 depth = gravity_acc / (0.5 * sponge.hydroelastic_modulus / sponge.hydroelastic_thickness);
    EXPECT_NEAR(pose(cube).translation().z(), 0.5 - depth, 0.15 * depth);
    EXPECT_TRUE(pose(cube).linear().isApprox(Eigen::Matrix3d::Identity(), 1e-3)) << pose(cube).linear();
    EXPECT_LT(motion(cube).linear_velocity.norm(), 0.01);
}

TEST_P(PhysicsSystemTest, SdfShapesShareTheirFieldAndMoreSdfPairsTakeALargerTier) {
    collide(place(Eigen::Vector3d::Zero()),
            geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()));
    const geometry::SdfShape cube = sdfBox(Eigen::Vector3f::Constant(0.4f));
    std::vector<Entity> cubes;
    for (int i = 0; i < 10; ++i) {
        cubes.push_back(rigidBody(Eigen::Vector3d(static_cast<f64>(i), 0.0, 0.21), 0.5));
        world_.write<BodyInertia>(cubes.back())->get().rotational = Eigen::Matrix3d::Identity() * 0.5 * 0.16 / 6.0;
        collide(cubes.back(), cube);
    }
    for (int i = 0; i < 100; ++i) {
        step(0.01);
    }
    ASSERT_TRUE(system_->tier());
    EXPECT_GE(system_->tier()->sdf_pairs, 10U);
    EXPECT_EQ(system_->rows().sdf_ranges.size(), 8U);
    for (const Entity body : cubes) {
        EXPECT_NEAR(pose(body).translation().z(), 0.2, 0.01);
        EXPECT_TRUE(pose(body).linear().isApprox(Eigen::Matrix3d::Identity(), 1e-3)) << pose(body).linear();
    }
}

TEST_P(PhysicsSystemTest, ABodyAtRestSleepsUntilPushedOrHit) {
    ground();
    const Entity box = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.5));
    collide(box, geometry::Box3f(Eigen::Vector3f::Ones()));
    const auto velocity = [&] {
        return (Eigen::Matrix<f64, 6, 1>() << motion(box).angular_velocity, motion(box).linear_velocity).finished();
    };
    const auto sleepsWithin = [&](int steps) {
        for (int i = 0; i < steps; ++i) {
            step(0.01);
            if (velocity().isZero(0.0)) {
                return true;
            }
        }
        return false;
    };

    ASSERT_TRUE(sleepsWithin(100));
    EXPECT_GE(world_.get<Rest>(box)->get().still_for, PhysicsSettings{}.rest_time);
    const Eigen::Vector3d asleep_at = pose(box).translation();
    for (int i = 0; i < 10; ++i) {
        step(0.01);
    }
    EXPECT_EQ(pose(box).translation(), asleep_at);

    world_.write<RigidMotion>(box)->get().force = Eigen::Vector3d(0.0, 0.0, 50.0);
    step(0.01);
    EXPECT_GT(velocity()(5), 0.0) << "a push wakes it";
    ASSERT_TRUE(sleepsWithin(200));

    const Entity ball = rigidBody(Eigen::Vector3d(0.0, 0.0, 1.5));
    collide(ball, geometry::Sphere3f(0.25f));
    bool woke = false;
    for (int i = 0; i < 100 && !woke; ++i) {
        step(0.01);
        woke = !velocity().isZero(0.0);
    }
    EXPECT_TRUE(woke) << "a body landing on it wakes it";
}

TEST_P(PhysicsSystemTest, FrictionTurnsASlidingBallToRolling) {
    ground();
    const Entity ball = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.5));
    collide(ball, geometry::Sphere3f(0.5f));
    world_.write<RigidMotion>(ball)->get().linear_velocity = Eigen::Vector3d(1.0, 0.0, 0.0);

    for (int i = 0; i < 100; ++i) {
        step(0.01);
    }
    // Friction at the contact point conserves the angular momentum about it, so the ball rolls at 5/7 of its speed.
    EXPECT_NEAR(motion(ball).linear_velocity.x(), 5.0 / 7.0, 0.05);
    EXPECT_NEAR(motion(ball).angular_velocity.y(), motion(ball).linear_velocity.x() / 0.5, 0.1);
}

TEST_P(PhysicsSystemTest, AFrictionlessBallKeepsSlidingWithoutTurning) {
    ContactMaterial ice;
    ice.dynamic_friction = 0.0;
    ground(ice);
    const Entity ball = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.5));
    collide(ball, geometry::Sphere3f(0.5f), ice);
    world_.write<RigidMotion>(ball)->get().linear_velocity = Eigen::Vector3d(1.0, 0.0, 0.0);

    for (int i = 0; i < 100; ++i) {
        step(0.01);
    }
    EXPECT_NEAR(motion(ball).linear_velocity.x(), 1.0, 0.02);
    EXPECT_NEAR(motion(ball).angular_velocity.norm(), 0.0, 0.02);
}

TEST_P(PhysicsSystemTest, ACompliantBallSinksByItsWeightOverItsStiffness) {
    ground();
    const Entity ball = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.5));
    ContactMaterial soft;
    soft.contact_stiffness = 1000.0;
    soft.contact_damping = 50.0;
    collide(ball, geometry::Sphere3f(0.5f), soft);

    for (int i = 0; i < 2000; ++i) {
        step(1e-3);
    }
    EXPECT_NEAR(pose(ball).translation().z(), 0.5 - gravity_acc / soft.contact_stiffness, 2e-4);
}

TEST_P(PhysicsSystemTest, ABallBouncesByItsRestitutionOnlyAboveTheBounceSpeed) {
    ContactMaterial bouncy;
    bouncy.restitution = 0.5;
    ground(bouncy);
    const auto rising = [&](f64 speed) {
        const Entity ball = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.52));
        collide(ball, geometry::Sphere3f(0.5f), bouncy);
        world_.write<RigidMotion>(ball)->get().linear_velocity = Eigen::Vector3d(0.0, 0.0, -speed);
        f64 fastest = 0.0;
        for (int i = 0; i < 30; ++i) {
            step(0.005);
            fastest = std::max(fastest, motion(ball).linear_velocity.z());
        }
        EXPECT_TRUE(world_.destroy(ball));
        return fastest;
    };
    EXPECT_NEAR(rising(4.0), 0.5 * (4.0 + gravity_acc * 0.005), 0.1);
    EXPECT_LT(rising(0.5 * bounce_speed), 0.05);
}

TEST_P(PhysicsSystemTest, SmallBallsRestWhereTheyLandOnABumpyHeightmap) {
    const int count = 41;
    Eigen::MatrixXf heights(count, count);
    for (int row = 0; row < count; ++row) {
        for (int col = 0; col < count; ++col) {
            const f64 x = col * 0.1 - 2.0;
            const f64 y = row * 0.1 - 2.0;
            heights(row, col) =
                static_cast<f32>(0.02 * std::sin(2.0 * EIGEN_PI * x / 1.5) * std::cos(2.0 * EIGEN_PI * y / 2.0));
        }
    }
    const geometry::Heightmapf map(heights, Eigen::Vector2f::Constant(0.1F));
    collide(place(Eigen::Vector3d::Zero()), map);
    // Foot-sized balls, smaller than a cell, on slopes, crests and folds between cells.
    const f64 radius = 0.0103;
    std::vector<Entity> balls;
    std::vector<Eigen::Vector2d> spots;
    for (int i = 0; i < 9; ++i) {
        const Eigen::Vector2d spot(-0.83 + 0.55 * (i % 3), -0.91 + 0.62 * (i / 3));
        const f64 h = map.sampleHeight(static_cast<f32>(spot.x()), static_cast<f32>(spot.y())).value();
        balls.push_back(rigidBody(Eigen::Vector3d(spot.x(), spot.y(), h + radius + 0.001), 0.05));
        collide(balls.back(), geometry::Sphere3f(static_cast<f32>(radius)));
        spots.push_back(spot);
    }
    for (int i = 0; i < 300; ++i) {
        step(0.001);
    }
    for (usize b = 0; b < balls.size(); ++b) {
        const Eigen::Vector3d at = pose(balls[b]).translation();
        const f64 h = map.sampleHeight(static_cast<f32>(at.x()), static_cast<f32>(at.y())).value();
        EXPECT_LT((at.head<2>() - spots[b]).norm(), 1e-3) << "ball " << b;
        EXPECT_NEAR(at.z(), h + radius, 1e-3) << "ball " << b;
        EXPECT_LT(motion(balls[b]).linear_velocity.norm(), 0.02) << "ball " << b;
    }
}

TEST_P(PhysicsSystemTest, AMovedBodyAndAMovedStaticColliderTakeTheirNewPlaces) {
    const Entity floor = ground();
    const Entity ball = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.5));
    collide(ball, geometry::Sphere3f(0.5f));
    for (int i = 0; i < 20; ++i) {
        step(0.01);
    }
    ASSERT_TRUE(
        world_.set(ball, ParentFromLocal{{}, Rigid::from(Rotation{}, Eigen::Vector3d(3.0, 0.0, 2.5)).unwrap()}));
    ASSERT_TRUE(
        world_.set(floor, ParentFromLocal{{}, Rigid::from(Rotation{}, Eigen::Vector3d(0.0, 0.0, 1.5)).unwrap()}));
    for (int i = 0; i < 200; ++i) {
        step(0.01);
    }
    EXPECT_NEAR(pose(ball).translation().x(), 3.0, 1e-3);
    EXPECT_NEAR(pose(ball).translation().z(), 2.5, 0.02) << "it rests on the raised ground";
}

TEST_P(PhysicsSystemTest, BodiesComeAndGoAndTheTierGrowsWithThem) {
    ground();
    std::vector<Entity> balls;
    for (int i = 0; i < 20; ++i) {
        const Entity ball = rigidBody(Eigen::Vector3d(1.2 * (i % 5) - 2.4, 1.2 * (i / 5) - 1.8, 0.6));
        collide(ball, geometry::Sphere3f(0.5f));
        balls.push_back(ball);
    }
    step(0.01);
    ASSERT_TRUE(system_->tier());
    EXPECT_EQ(system_->tier()->bodies, 32U);
    for (int i = 0; i < 20; i += 2) {
        ASSERT_TRUE(world_.destroy(balls[i]));
    }
    for (int i = 0; i < 100; ++i) {
        step(0.01);
    }
    EXPECT_EQ(system_->rows().bodyCount(), 10U);
    ASSERT_TRUE(system_->tier());
    EXPECT_EQ(system_->tier()->bodies, 16U);
    for (int i = 1; i < 20; i += 2) {
        EXPECT_NEAR(pose(balls[i]).translation().z(), 0.5, 0.02);
    }
}

TEST_P(PhysicsSystemTest, AFastBallLandsWithinAStepWithoutBouncing) {
    ground();
    const Entity ball = rigidBody(Eigen::Vector3d(0.0, 0.0, 1.0));
    collide(ball, geometry::Sphere3f(0.5f));
    world_.write<RigidMotion>(ball)->get().linear_velocity = Eigen::Vector3d(0.0, 0.0, -8.0);

    f64 lowest = 1.0;
    f64 rising = 0.0;
    for (int i = 0; i < 50; ++i) {
        step(0.01);
        lowest = std::min(lowest, pose(ball).translation().z());
        rising = std::max(rising, motion(ball).linear_velocity.z());
    }
    EXPECT_GT(lowest, 0.5 - 1e-3);
    EXPECT_LT(rising, 0.05);
}

TEST_P(PhysicsSystemTest, RollingFrictionStopsARollingBallWhereItsWorkTakesItsEnergy) {
    ContactMaterial rubber;
    rubber.rolling_friction = 0.02;
    collide(place(Eigen::Vector3d(0.0, 0.0, -0.5)), geometry::Box3f(Eigen::Vector3f(20.0f, 20.0f, 1.0f)), rubber);
    // A solid ball: 2/5 m r^2 is the 0.1 m `rigidBody` gives it.
    const Entity ball = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.5));
    collide(ball, geometry::Sphere3f(0.5f), rubber);
    RigidMotion &rolling = world_.write<RigidMotion>(ball)->get();
    rolling.linear_velocity = Eigen::Vector3d(1.0, 0.0, 0.0);
    rolling.angular_velocity = Eigen::Vector3d(0.0, 2.0, 0.0);

    for (int i = 0; i < 500; ++i) {
        step(0.01);
    }
    EXPECT_LT(motion(ball).linear_velocity.norm(), PhysicsSettings{}.still_speed);
    // The rolling torque mu_r m g decelerates the rolling ball at mu_r g / (r (1 + 2/5)).
    const f64 deceleration = 0.02 * gravity_acc / (0.5 * 1.4);
    EXPECT_NEAR(pose(ball).translation().x(), 1.0 / (2.0 * deceleration), 0.15);
}

TEST_P(PhysicsSystemTest, TorsionalFrictionStopsASpinningBallAndNoneKeepsItSpinning) {
    const auto spin = [&](f64 torsional, f64 at) {
        ContactMaterial material;
        material.torsional_friction = torsional;
        collide(place(Eigen::Vector3d(at, 0.0, -0.5)), geometry::Box3f(Eigen::Vector3f(2.0f, 2.0f, 1.0f)), material);
        const Entity ball = rigidBody(Eigen::Vector3d(at, 0.0, 0.5));
        collide(ball, geometry::Sphere3f(0.5f), material);
        world_.write<RigidMotion>(ball)->get().angular_velocity = Eigen::Vector3d(0.0, 0.0, 2.0);
        return ball;
    };
    const Entity braked = spin(0.01, 0.0);
    const Entity free = spin(0.0, 10.0);
    // The torque mu_s m g stops the spin of 2 rad/s, against the inertia 0.1, within 2 s.
    for (int i = 0; i < 300; ++i) {
        step(0.01);
    }
    EXPECT_LT(motion(braked).angular_velocity.norm(), PhysicsSettings{}.still_spin);
    EXPECT_NEAR(motion(free).angular_velocity.z(), 2.0, 0.02);
}

TEST_P(PhysicsSystemTest, SpinAndRollingFrictionStopACylinderCirclingOnItsRim) {
    collide(place(Eigen::Vector3d::Zero()),
            geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()));
    // A wooden cylinder 0.25 m long and 0.1 m in radius lands on its rim spinning, and would circle on it as Euler's
    // disk does for seconds without either friction.
    const auto drop = [&](f64 friction, f64 x) {
        ContactMaterial material;
        material.rolling_friction = friction;
        material.torsional_friction = friction;
        const Eigen::Vector3d at(x, 0.0, 0.4);
        const Entity body = place(at);
        const f64 mass = 400.0 * EIGEN_PI * 0.01 * 0.25;
        const f64 across = mass * (3.0 * 0.01 + 0.0625) / 12.0;
        EXPECT_TRUE(
            world_.emplace(body, BodyInertia{mass, Eigen::Vector3d(across, across, mass * 0.005).asDiagonal()}));
        EXPECT_TRUE(world_.emplace(body, RigidMotion{Eigen::Vector3d(1.0, 0.5, 2.0)}));
        const Rotation tilted =
            Rotation::from(Eigen::AngleAxisd(2.8, Eigen::Vector3d::UnitX()).toRotationMatrix()).unwrap();
        EXPECT_TRUE(world_.set(body, ParentFromLocal{{}, Rigid::from(tilted, at).unwrap()}));
        collide(body, geometry::Cylinderf(0.25f, 0.1f), material);
        return body;
    };
    const Entity braked = drop(0.002, 0.0);
    const Entity free = drop(0.0, 3.0);
    for (int i = 0; i < 3000; ++i) {
        step(0.001);
    }
    const auto speed = [&](Entity body) {
        return motion(body).angular_velocity.norm() + motion(body).linear_velocity.norm();
    };
    EXPECT_EQ(speed(braked), 0.0) << "it came to rest and sleeps";
    EXPECT_GT(speed(free), 0.1);
}

TEST_P(PhysicsSystemTest, CollidersOfOneBodyOrOfNoneDoNotPushEachOther) {
    collide(place(Eigen::Vector3d(10.0, 0.0, 0.0)), geometry::Sphere3f(0.5f));
    collide(place(Eigen::Vector3d(10.5, 0.0, 0.0)), geometry::Sphere3f(0.5f));
    const Entity body = rigidBody(Eigen::Vector3d::Zero());
    collide(body, geometry::Sphere3f(0.5f));
    collide(place(Eigen::Vector3d(0.5, 0.0, 0.0), body), geometry::Sphere3f(0.5f));
    const f64 dt = 0.1;

    step(dt);
    EXPECT_NEAR(motion(body).linear_velocity.z(), -gravity_acc * dt, exact());
    EXPECT_NEAR(motion(body).linear_velocity.x(), 0.0, exact());
    EXPECT_TRUE(motion(body).angular_velocity.isZero(exact()));
}

TEST_P(PhysicsSystemTest, ABodyMustHaveInertiaAndSitInWorldSpace) {
    const Entity body = place(Eigen::Vector3d::Zero());
    ASSERT_TRUE(world_.emplace(body, RigidMotion{}));
    EXPECT_TRUE(tryStep(0.01).is_err());
    ASSERT_TRUE(world_.emplace(body, BodyInertia{0.0}));
    EXPECT_TRUE(tryStep(0.01).is_err());
    ASSERT_TRUE(world_.set(body, BodyInertia{1.0}));
    EXPECT_TRUE(tryStep(0.01).is_err()) << "a rigid body cannot turn without a rotational inertia";
    ASSERT_TRUE(world_.set(body, BodyInertia{1.0, Eigen::Matrix3d::Identity() * 0.1}));
    const auto stepped = tryStep(0.01);
    EXPECT_TRUE(stepped) << stepped.unwrap_err();

    const Entity nested = particle(Eigen::Vector3d::Zero());
    ASSERT_TRUE(world_.set(nested, ParentFromLocal{body, Rigid{}}));
    const auto failed = tryStep(0.01);
    ASSERT_TRUE(failed.is_err());
    EXPECT_NE(failed.unwrap_err().find("body " + world::describe(nested)), std::string::npos) << failed.unwrap_err();
}

TEST_P(PhysicsSystemTest, EveryBodyStepsAndOneOfTwoKindsFailsTheStepNamingIt) {
    const Entity body = rigidBody(Eigen::Vector3d(0.0, 0.0, 10.0));
    const Entity mote = particle(Eigen::Vector3d(3.0, 0.0, 10.0));
    step(0.01);
    EXPECT_LT(motion(body).linear_velocity.z(), 0.0);
    EXPECT_LT(world_.get<PointMotion>(mote)->get().velocity.z(), 0.0);

    ASSERT_TRUE(world_.emplace(mote, RigidMotion{}));
    const auto failed = tryStep(0.01);
    ASSERT_TRUE(failed.is_err());
    EXPECT_NE(failed.unwrap_err().find("body " + world::describe(mote)), std::string::npos) << failed.unwrap_err();
    EXPECT_NE(failed.unwrap_err().find("more than one of"), std::string::npos) << failed.unwrap_err();
}

TEST_P(PhysicsSystemTest, AScaledColliderOrAHeightmapOnABodyFailsTheStep) {
    const Entity scaled = world_.create();
    ASSERT_TRUE(world_.emplace(
        scaled, ParentFromLocal{
                    {}, utils::SimilarityTransform<f64, 3>::from(Rotation{}, 2.0, Eigen::Vector3d::Zero()).unwrap()}));
    collide(scaled, geometry::Sphere3f(0.5f));
    EXPECT_TRUE(tryStep(0.01).is_err());
    ASSERT_TRUE(world_.destroy(scaled));

    const Entity body = rigidBody(Eigen::Vector3d::Zero());
    collide(body, geometry::Heightmapf(Eigen::MatrixXf::Zero(2, 2), Eigen::Vector2f::Ones()));
    const auto failed = tryStep(0.01);
    ASSERT_TRUE(failed.is_err());
    EXPECT_NE(failed.unwrap_err().find("bounds no volume"), std::string::npos) << failed.unwrap_err();
}

TEST_P(PhysicsSystemTest, APendulumSwingsAtItsSmallAngleRate) {
    const Entity root = place(Eigen::Vector3d::Zero());
    const Entity hinge =
        joint(root, "hinge", kinematics::RevoluteJointParam(Eigen::Vector3f::UnitY()), {}, Eigen::Vector3d(0, 0, 3));
    const Entity bob =
        link(hinge, "bob", BodyInertia{1.0, Eigen::Matrix3d::Identity() * 1e-4, Eigen::Vector3d(0, 0, -1)});
    ASSERT_TRUE(articulate(world_, root, {bob}));
    const f64 swing = 0.1;
    world_.write<Articulation>(root)->get().q(0) = swing;

    const f64 time_step = 0.01;
    const f64 rate = std::sqrt(gravity_acc / (1.0 + 1e-4));
    const int quarter_period = static_cast<int>(std::round(EIGEN_PI / 2 / rate / time_step));
    for (int i = 0; i < quarter_period; ++i) {
        step(time_step);
    }
    EXPECT_NEAR(articulation(root).q(0), 0.0, 0.01);
    EXPECT_NEAR(articulation(root).v(0), -swing * rate, 0.01);
    const Eigen::Matrix3d turned =
        Eigen::AngleAxisd(articulation(root).q(0), Eigen::Vector3d::UnitY()).toRotationMatrix();
    EXPECT_TRUE(pose(bob).linear().isApprox(turned, 1e-9)) << "the bob is posed at the hinge's angle";
}

/// A unit mass sliding along world x, where gravity does not act, on a prismatic joint out of a root at the origin.
class ArticulationJointTest : public PhysicsSystemTest {
protected:
    static constexpr f64 time_step = 0.01;

    void slide(const JointDynamics &dynamics, const Option<Actuator> &driver = none, f64 v = 0.0,
               kinematics::JointParam param = kinematics::PrismaticJointParam(Eigen::Vector3f::UnitX())) {
        root_ = place(Eigen::Vector3d::Zero());
        joint_ = joint(root_, "slide", std::move(param), dynamics);
        if (driver) {
            ASSERT_TRUE(world_.emplace(joint_, *driver));
        }
        const Entity body = link(joint_, "body", BodyInertia{1.0, Eigen::Matrix3d::Identity() * 1e-4});
        ASSERT_TRUE(articulate(world_, root_, {body}));
        world_.write<Articulation>(root_)->get().v(0) = v;
    }

    void push(int count, f64 tau = 0.0) {
        for (int i = 0; i < count; ++i) {
            world_.write<Articulation>(root_)->get().tau.setConstant(tau);
            step(time_step);
        }
    }

    static Actuator servo(MotorControl control, f64 kp, f64 kv, f64 gear) {
        Actuator made;
        made.motor.control = control;
        made.motor.kp = kp;
        made.motor.kv = kv;
        made.gear = gear;
        return made;
    }

    f64 q() const { return articulation(root_).q(0); }
    f64 v() const { return articulation(root_).v(0); }

    Entity root_;
    Entity joint_;
};

TEST_P(ArticulationJointTest, ArmatureAddsToTheMassAForceAccelerates) {
    slide(JointDynamics{0.0, 0.0, 0.0, 0.0, 1.0});
    push(1, 2.0);
    EXPECT_NEAR(v(), time_step * 2.0 / (1.0 + 1.0), solved());
    EXPECT_EQ(articulation(root_).tau(0), 0.0) << "a force acts for one step";
}

TEST_P(ArticulationJointTest, AnActuatorsRotorInertiaIsInItsJointsArmatureOnce) {
    // As a prefab spawns it: the joint's armature already holds the rotor's gear^2 * rotor_inertia.
    Actuator driver = servo(MotorControl::Torque, 0.0, 0.0, 2.0);
    driver.motor.rotor_inertia = 0.25;
    driver.control = 1.0;
    slide(JointDynamics{0.0, 0.0, 0.0, 0.0, 2.0 * 2.0 * 0.25}, driver);
    push(1);
    EXPECT_NEAR(v(), time_step * 2.0 / (1.0 + 1.0), solved());
}

TEST_P(ArticulationJointTest, DampingActsOnTheVelocityAtTheStepsEnd) {
    slide(JointDynamics{1000.0}, none, 1.0);
    push(1);
    EXPECT_NEAR(v(), 1.0 / (1.0 + time_step * 1000.0), solved());
}

TEST_P(ArticulationJointTest, ASpringPullsTowardItsReference) {
    slide(JointDynamics{0.0, 0.0, 4.0, 0.5});
    // Undamped at sqrt(4) rad/s, it swings through its reference after a quarter period.
    push(static_cast<int>(std::round(EIGEN_PI / 4.0 / time_step)));
    EXPECT_NEAR(q(), 0.5, 0.02);
    EXPECT_NEAR(v(), 2.0 * 0.5, 0.05);
}

TEST_P(ArticulationJointTest, DryFrictionHoldsAJointUntilAForceExceedsIt) {
    slide(JointDynamics{0.0, 1.0});
    push(10, 0.5);
    EXPECT_NEAR(v(), 0.0, 1e-3);
    EXPECT_NEAR(q(), 0.0, 1e-4);
    push(1, 3.0);
    EXPECT_NEAR(v(), time_step * (3.0 - 1.0), 1e-3);
}

TEST_P(ArticulationJointTest, AnActuatorDrivesItsJointThroughItsGear) {
    Actuator driver = servo(MotorControl::Position, 100.0, 20.0, 2.0);
    driver.control = 1.0;
    slide(JointDynamics{}, driver);
    push(1);
    // The motor at 0 pushes 100 toward 1; the joint feels twice that, and the servo is implicit: its stiffness
    // h gear^2 (h kp + kv) adds to the unit mass.
    EXPECT_NEAR(world_.get<Actuator>(joint_)->get().force, 100.0, 100.0 * solved());
    EXPECT_NEAR(v(), time_step * 200.0 / (1.0 + time_step * 4.0 * (time_step * 100.0 + 20.0)), solved());

    push(300);
    EXPECT_NEAR(q(), 0.5, 1e-3);
    EXPECT_NEAR(world_.get<Actuator>(joint_)->get().force, 0.0, 0.1);
}

TEST_P(ArticulationJointTest, ADcMotorRunsUpItsTorqueSpeedCurveWithinItsEffortLimit) {
    // At full torque command the force is the effort limit 4 until the curve 10 (1 - v / 5) falls below it at v = 3,
    // 0.75 s in, and the curve after: v = 5 - 2 exp(-2 (t - 0.75)), toward the no-load speed.
    Actuator driver = servo(MotorControl::Torque, 0.0, 0.0, 1.0);
    driver.motor.effort_limit = 4.0;
    driver.motor.dc = DcSaturation{10.0, 5.0};
    driver.control = 100.0;
    slide(JointDynamics{}, driver);
    push(50);
    EXPECT_NEAR(v(), 2.0, 1e-4);
    EXPECT_NEAR(world_.get<Actuator>(joint_)->get().force, 4.0, 1e-4);
    push(150);
    EXPECT_NEAR(v(), 5.0 - (2.0 * std::exp(-2.5)), 0.01);
    EXPECT_NEAR(world_.get<Actuator>(joint_)->get().force, 10.0 * (1.0 - (v() / 5.0)), 0.05);
    push(300);
    EXPECT_LT(v(), 5.0) << "and never past it";
    EXPECT_GT(v(), 4.99);
}

TEST_P(ArticulationJointTest, ASpringOrActuatorNeedsOneDegreeOfFreedom) {
    slide(JointDynamics{0.0, 0.0, 1.0}, none, 0.0, kinematics::SphericalJointParam{});
    EXPECT_TRUE(tryStep(time_step).is_err());
}

TEST_P(ArticulationJointTest, NegativeDampingFailsTheStep) {
    slide(JointDynamics{-1.0});
    EXPECT_TRUE(tryStep(time_step).is_err());
}

TEST_P(ArticulationJointTest, DryFrictionStopsASlidingJointWithoutReversingIt) {
    slide(JointDynamics{0.0, 10.0}, none, 1.0);
    push(5);
    EXPECT_NEAR(v(), 1.0 - (5 * time_step * 10.0), 1e-3);
    push(15);
    EXPECT_NEAR(v(), 0.0, 1e-3);
    EXPECT_NEAR(q(), 0.5 * 1.0 * 1.0 / 10.0, 0.01);
}

TEST_P(PhysicsSystemTest, AJointStopHoldsItsLinkAtTheLimit) {
    const Entity root = place(Eigen::Vector3d::Zero());
    kinematics::JointLimit limit;
    limit.lower = -0.2;
    limit.upper = 0.2;
    const Entity hinge = joint(root, "hinge", kinematics::RevoluteJointParam(Eigen::Vector3f::UnitY(), limit), {},
                               Eigen::Vector3d(0, 0, 3));
    ASSERT_TRUE(articulate(
        world_, root,
        {link(hinge, "bob", BodyInertia{1.0, Eigen::Matrix3d::Identity() * 1e-4, Eigen::Vector3d(0, 0, -1)})}));
    // Free, it would swing out to about 0.64 rad.
    world_.write<Articulation>(root)->get().v(0) = 2.0;

    f64 widest = 0.0;
    for (int i = 0; i < 2000; ++i) {
        step(1e-3);
        widest = std::max(widest, std::abs(articulation(root).q(0)));
    }
    EXPECT_LT(widest, 0.2 + 1e-3);
    EXPECT_GT(widest, 0.2 - 1e-3);
}

TEST_P(PhysicsSystemTest, AnArticulationComesToRestOnStaticGround) {
    ground();
    const Entity root = place(Eigen::Vector3d(0.0, 0.0, 2.0));
    const Entity body = link(root, "body", BodyInertia{1.0, Eigen::Matrix3d::Identity() * 1e-4});
    collide(place(Eigen::Vector3d::Zero(), body), geometry::Sphere3f(0.5f));
    ASSERT_TRUE(articulate(world_, root, {body}));

    for (int i = 0; i < 300; ++i) {
        step(0.01);
    }
    EXPECT_NEAR((pose(root) * pose(body)).translation().z(), 0.5, 0.02);
    EXPECT_LT(articulation(root).v.norm(), 0.1);
}

constexpr u32 no_triangle = std::numeric_limits<u32>::max();

SceneQuery ray(const Eigen::Vector3d &origin, const Eigen::Vector3d &direction, f64 distance) {
    SceneQuery query;
    query.origin = origin;
    query.direction = direction;
    query.distance = distance;
    return query;
}

TEST_P(PhysicsSystemTest, SceneQueriesMeetTheNearestShapeTheySeeAlongTheirPath) {
    EXPECT_FALSE(system_->query({ray(Eigen::Vector3d::Zero(), -Eigen::Vector3d::UnitZ(), 1.0)}));
    const Entity floor = ground();
    const Entity ball = place(Eigen::Vector3d(3.0, 0.0, 0.5));
    collide(ball, geometry::Sphere3f(0.5f));
    const Entity box = rigidBody(Eigen::Vector3d(0.0, 3.0, 1.0));
    collide(box, geometry::Box3f(Eigen::Vector3f::Constant(0.5f)));
    step(1e-4);
    const f64 top = pose(box).translation().z() + 0.25;

    SceneQuery cast = ray(Eigen::Vector3d(0.0, 3.0, 3.0), -Eigen::Vector3d::UnitZ(), 5.0);
    cast.kind = SceneQuery::Kind::Sphere;
    cast.size = Eigen::Vector3d(0.1, 0.0, 0.0);
    SceneQuery overlap = ray(Eigen::Vector3d(0.0, 0.0, 0.05), Eigen::Vector3d::UnitZ(), 0.0);
    overlap.kind = SceneQuery::Kind::Box;
    overlap.size = Eigen::Vector3d::Constant(0.1);
    SceneQuery passing = ray(Eigen::Vector3d(0.0, 3.0, 3.0), -Eigen::Vector3d::UnitZ(), 5.0);
    passing.ignore_body = box;
    SceneQuery masked = ray(Eigen::Vector3d(0.0, 0.0, 2.0), -Eigen::Vector3d::UnitZ(), 5.0);
    masked.mask = 2;
    auto hits = system_->query({ray(Eigen::Vector3d(0.0, 0.0, 2.0), -Eigen::Vector3d::UnitZ(), 5.0),
                                ray(Eigen::Vector3d(3.0, 0.0, 3.0), -Eigen::Vector3d::UnitZ(), 5.0), cast, overlap,
                                ray(Eigen::Vector3d(0.0, 0.0, 2.0), Eigen::Vector3d::UnitZ(), 5.0), passing, masked});
    ASSERT_TRUE(hits) << hits.unwrap_err();
    const std::vector<SceneHit> &found = hits.unwrap();
    ASSERT_EQ(found.size(), 7U);
    const f64 tolerance = 1e3 * exact();
    EXPECT_EQ(found[0].collider.value_or(Entity{}), floor);
    EXPECT_NEAR(found[0].distance, 2.0, tolerance);
    EXPECT_TRUE(found[0].normal.isApprox(Eigen::Vector3d::UnitZ(), tolerance));
    EXPECT_LT(found[0].point.norm(), tolerance);
    EXPECT_EQ(found[1].collider.value_or(Entity{}), ball);
    EXPECT_NEAR(found[1].distance, 2.0, tolerance);
    EXPECT_EQ(found[2].collider.value_or(Entity{}), box);
    EXPECT_NEAR(found[2].distance, 3.0 - top - 0.1, 1e-3);
    EXPECT_NEAR(found[2].point.z(), top, 1e-3);
    EXPECT_EQ(found[3].collider.value_or(Entity{}), floor);
    EXPECT_EQ(found[3].distance, 0.0);
    EXPECT_FALSE(found[4].collider);
    EXPECT_EQ(found[4].distance, 5.0);
    EXPECT_EQ(found[5].collider.value_or(Entity{}), floor);
    EXPECT_NEAR(found[5].distance, 3.0, tolerance);
    EXPECT_FALSE(found[6].collider);

    // More queries than the batch held grow it.
    std::vector<SceneQuery> many(100, ray(Eigen::Vector3d(3.0, 0.0, 3.0), -Eigen::Vector3d::UnitZ(), 5.0));
    auto grown = system_->query(many);
    ASSERT_TRUE(grown) << grown.unwrap_err();
    for (const SceneHit &hit : grown.unwrap()) {
        EXPECT_EQ(hit.collider.value_or(Entity{}), ball);
        EXPECT_NEAR(hit.distance, 2.0, tolerance);
    }
}

TEST_P(PhysicsSystemTest, ARayOntoAMeshNamesTheTriangleItMeets) {
    const std::vector<Eigen::Vector3f> positions{{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f},
                                                 {2.0f, 0.0f, 0.5f}, {3.0f, 0.0f, 0.5f}, {2.0f, 1.0f, 0.5f}};
    const std::vector<geometry::PointIndex> corners{geometry::PointIndex(0), geometry::PointIndex(1),
                                                    geometry::PointIndex(2), geometry::PointIndex(3),
                                                    geometry::PointIndex(4), geometry::PointIndex(5)};
    auto mesh = geometry::SurfaceMesh::fromPolygons(positions, std::vector<u32>(2, 3), corners);
    ASSERT_TRUE(mesh);
    const Entity surface = place(Eigen::Vector3d::Zero());
    collide(surface, geometry::TriangleMeshf(std::move(mesh).unwrap()));
    // The System steps, and so answers queries, once a world has a body.
    rigidBody(Eigen::Vector3d(10.0, 10.0, 10.0));
    step(0.01);

    auto hits = system_->query({ray(Eigen::Vector3d(2.2, 0.2, 2.0), -Eigen::Vector3d::UnitZ(), 5.0),
                                ray(Eigen::Vector3d(0.2, 0.2, 2.0), -Eigen::Vector3d::UnitZ(), 5.0)});
    ASSERT_TRUE(hits) << hits.unwrap_err();
    EXPECT_EQ(hits.unwrap()[0].collider.value_or(Entity{}), surface);
    EXPECT_EQ(hits.unwrap()[0].triangle.value_or(no_triangle), 1U);
    EXPECT_NEAR(hits.unwrap()[0].distance, 1.5, 1e3 * exact());
    EXPECT_EQ(hits.unwrap()[1].triangle.value_or(no_triangle), 0U);
    EXPECT_NEAR(hits.unwrap()[1].distance, 2.0, 1e3 * exact());
}

TEST_P(PhysicsSystemTest, AHeightScanReadsTheShapesUnderItsHeadingButNotItsOwnLinks) {
    ground();
    collide(place(Eigen::Vector3d(0.0, 1.0, 0.15)), geometry::Box3f(Eigen::Vector3f(0.4f, 0.4f, 0.3f)));
    const Rotation yawed =
        Rotation::from(Eigen::AngleAxisd(0.5 * EIGEN_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix()).unwrap();
    const Entity root = scene_->create();
    ASSERT_TRUE(world_.emplace(root, ParentFromLocal{{}, Rigid::from(yawed, Eigen::Vector3d(0, 0, 2)).unwrap()}));
    const Entity body = link(root, "body", BodyInertia{1.0, Eigen::Matrix3d::Identity() * 1e-2});
    collide(place(Eigen::Vector3d::Zero(), body), geometry::Sphere3f(0.2f));
    ASSERT_TRUE(articulate(world_, root, {body}));
    // Turned by the root's heading, +x points along world +y, over the box; -30 x is past the ground.
    ASSERT_TRUE(world_.emplace(root, HeightScan{body, {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {-30.0, 0.0, 0.0}}, {}}));

    step(0.01);
    // The colliders' sizes are f32.
    const f64 tolerance = std::max(1e3 * exact(), 1e-6);
    const std::vector<f64> &heights = world_.get<HeightScan>(root)->get().heights;
    ASSERT_EQ(heights.size(), 3U);
    EXPECT_NEAR(heights[0], 0.0, tolerance);
    EXPECT_NEAR(heights[1], 0.3, tolerance);
    EXPECT_LT(heights[2], -1e29);

    // Moved off the box, the scan follows.
    ASSERT_TRUE(world_.set(root, ParentFromLocal{{}, Rigid::from(yawed, Eigen::Vector3d(0, -3, 2)).unwrap()}));
    step(0.01);
    EXPECT_NEAR(world_.get<HeightScan>(root)->get().heights[1], 0.0, tolerance);
}

TEST_P(PhysicsSystemTest, CollidersMeetUnlessTheirFiltersKeepThemApart) {
    ground();
    const geometry::Box3f box(Eigen::Vector3f::Constant(0.2f));
    const CollisionFilter loner{2, ~2U};
    const Entity under = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.1));
    EXPECT_TRUE(scene_->emplace(under, Collider{box, {}, loner}));
    const Entity over = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.35));
    EXPECT_TRUE(scene_->emplace(over, Collider{box, {}, loner}));
    // Two articulations' links meet each other, as other colliders do.
    Entity upper;
    for (const f64 z : {0.1, 0.35}) {
        const Entity root = place(Eigen::Vector3d(1.0, 0.0, z));
        upper = link(root, "body", BodyInertia{1.0, Eigen::Matrix3d::Identity() * 0.1});
        collide(upper, box);
        ASSERT_TRUE(articulate(world_, root, {upper}));
    }
    for (int i = 0; i < 100; ++i) {
        step(0.01);
    }
    // The upper box falls through the lower one, whose group its mask leaves out, onto the ground.
    EXPECT_NEAR(pose(over).translation().z(), 0.1, 1e-2);
    EXPECT_NEAR(pose(under).translation().z(), 0.1, 1e-2);
    // The upper link hangs from its root at 0.35.
    EXPECT_NEAR(pose(upper).translation().z() + 0.35, 0.3, 1e-2) << "the upper link rests on the lower one";
}

TEST_P(PhysicsSystemTest, AContactReportTellsWhatItsColliderTouchesAndWhenTouchesBeginAndEnd) {
    const Entity floor = ground();
    const f64 mass = 2.0;
    const Entity body = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.1), mass);
    collide(body, geometry::Box3f(Eigen::Vector3f::Constant(0.2f)));
    ASSERT_TRUE(scene_->emplace(body, ContactReport{}));

    step(0.01);
    const ContactReport *report = &world_.get<ContactReport>(body)->get();
    ASSERT_EQ(report->touches.size(), 1U);
    EXPECT_EQ(report->touches[0].other, floor);
    EXPECT_TRUE(report->touches[0].began);
    EXPECT_TRUE(report->ended.empty());

    for (int i = 0; i < 50; ++i) {
        step(0.01);
    }
    report = &world_.get<ContactReport>(body)->get();
    ASSERT_EQ(report->touches.size(), 1U);
    const ContactTouch &touch = report->touches[0];
    EXPECT_FALSE(touch.began);
    EXPECT_GE(touch.points, 4U);
    EXPECT_NEAR(touch.point.z(), 0.0, 2e-3);
    EXPECT_NEAR(touch.normal.z(), 1.0, 1e-4);
    const f64 weight = mass * PhysicsSettings{}.gravity.norm();
    EXPECT_NEAR(touch.force.z(), weight, 1e-2 * weight) << "the ground holds the box's weight";
    EXPECT_NEAR(touch.force.head<2>().norm(), 0.0, 1e-2 * weight);

    // Lifted off the ground, the box touches nothing and its touch ends once.
    ASSERT_TRUE(world_.set(body, ParentFromLocal{{}, Rigid::from(Rotation{}, Eigen::Vector3d(0, 0, 3)).unwrap()}));
    step(0.01);
    report = &world_.get<ContactReport>(body)->get();
    EXPECT_TRUE(report->touches.empty());
    EXPECT_EQ(report->ended, std::vector<Entity>{floor});
    step(0.01);
    EXPECT_TRUE(world_.get<ContactReport>(body)->get().ended.empty());
}

TEST_P(PhysicsSystemTest, HeldWorldsStepOnTheDeviceAsTheSystemStepsThem) {
    // A free box and an articulated one fall onto the ground, in this world and in another the System steps alone.
    const auto build = [](world::World &world) {
        const auto placed = [&](const Eigen::Vector3d &position, Entity parent = {}) {
            const Entity entity = world.create();
            EXPECT_TRUE(world.emplace(entity, ParentFromLocal{parent, Rigid::from(Rotation{}, position).unwrap()}));
            return entity;
        };
        const geometry::Box3f box(Eigen::Vector3f::Constant(0.2f));
        EXPECT_TRUE(world.emplace(placed(Eigen::Vector3d(0.0, 0.0, -0.5)),
                                  Collider{geometry::Box3f(Eigen::Vector3f(10.0f, 10.0f, 1.0f)), {}}));
        const Entity body = placed(Eigen::Vector3d(0.0, 0.0, 0.15));
        EXPECT_TRUE(world.emplace(body, BodyInertia{1.0, Eigen::Matrix3d::Identity() / 150.0}));
        EXPECT_TRUE(world.emplace(body, RigidMotion{}));
        EXPECT_TRUE(world.emplace(body, Collider{box, {}}));
        const Entity root = placed(Eigen::Vector3d(1.0, 0.0, 0.15));
        const Entity link = placed(Eigen::Vector3d::Zero(), root);
        EXPECT_TRUE(world.emplace(link, world::Name{"box"}));
        EXPECT_TRUE(world.emplace(link, BodyInertia{1.0, Eigen::Matrix3d::Identity() / 150.0}));
        EXPECT_TRUE(world.emplace(link, Collider{box, {}}));
        EXPECT_TRUE(articulate(world, root, {link}));
        return std::make_pair(body, root);
    };
    const auto [body, root] = build(world_);
    world::World alone{world::WorldOptions{1}};
    alone.addDerivation<TransformHierarchy>();
    const auto [alone_body, alone_root] = build(alone);
    world::Schedule schedule;
    auto added = schedule.add<PhysicsSystem>(alone, options_);
    ASSERT_TRUE(added) << added.unwrap_err();
    const f64 dt = 0.01;
    ASSERT_TRUE(schedule.setFixedStep(added.unwrap().get(), Duration{dt}));
    for (int i = 0; i < 11; ++i) {
        const auto ran = schedule.run(Duration{dt});
        ASSERT_TRUE(ran) << ran.unwrap_err();
    }

    for (int i = 0; i < 3; ++i) {
        step(dt);
    }
    PhysicsSystem::Context access(world_);
    const auto measured = system_->measure(access);
    ASSERT_TRUE(measured) << measured.unwrap_err();
    EXPECT_EQ(measured.unwrap().bodies, 2U);
    EXPECT_EQ(measured.unwrap().shapes, 3U);
    EXPECT_EQ(measured.unwrap().static_shapes, 1U);
    EXPECT_EQ(measured.unwrap().worlds, 1U);
    ASSERT_EQ(measured.unwrap().articulations.size(), 1U);
    EXPECT_EQ(measured.unwrap().articulations[0].first, root);
    const auto held = system_->hold(access, dt);
    ASSERT_TRUE(held) << held.unwrap_err();
    ASSERT_TRUE(system_->heldRow(root));
    ASSERT_NE(system_->heldBatch(), nullptr);
    EXPECT_NE(system_->heldBatch()->find("tree_state.q"), nullptr);
    const auto refused = tryStep(dt);
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.unwrap_err().find("held"), std::string::npos) << refused.unwrap_err();
    for (int i = 0; i < 5; ++i) {
        const auto advanced = system_->advance(access);
        ASSERT_TRUE(advanced) << advanced.unwrap_err();
    }
    const auto released = system_->release(access);
    ASSERT_TRUE(released) << released.unwrap_err();
    for (int i = 0; i < 3; ++i) {
        step(dt);
    }

    const f64 close = std::max(1e-12, 10.0 * solved());
    const Rigid &alone_pose =
        transformAs<Rigid>(alone.get<ParentFromLocal>(alone_body)->get().transform).unwrap().get();
    EXPECT_TRUE(pose(body).translation().isApprox(alone_pose.translation(), close))
        << pose(body).translation().transpose() << " against " << alone_pose.translation().transpose();
    EXPECT_LT((articulation(root).q - alone.get<Articulation>(alone_root)->get().q).norm(), close)
        << articulation(root).q.transpose();
    // The free box fell onto the ground, whose top is at 0.
    EXPECT_LT(pose(body).translation().z(), 0.12);
}

TEST_P(PhysicsSystemTest, ShapesOfDifferentWorldsNeverShareAMaterialRowAndSharedStaticsShareOne) {
    ground();
    for (u32 w = 0; w < 2; ++w) {
        for (int k = 0; k < 2; ++k) {
            const Entity box = rigidBody(Eigen::Vector3d(k, 3.0 * w, 0.15));
            collide(box, geometry::Box3f(Eigen::Vector3f::Constant(0.1f)));
            ASSERT_TRUE(world_.emplace(box, PhysicsWorld{w}));
        }
    }
    PhysicsSystem::Context access(world_);
    const auto held = system_->hold(access, 0.01);
    ASSERT_TRUE(held) << held.unwrap_err();
    auto materials = system_->heldBatch()->read<i32>("shapes.material");
    auto worlds = system_->heldBatch()->read<i32>("shapes.world");
    auto bodies = system_->heldBatch()->read<i32>("shapes.body");
    ASSERT_TRUE(materials && worlds && bodies);
    // Per world, then the shared statics (-1), the material rows its shapes take.
    std::map<i32, std::set<i32>> taken;
    for (usize row = 0; row < 5; ++row) {
        const i32 w = bodies.unwrap()[row] >= 0 ? worlds.unwrap()[row] : -1;
        taken[w].insert(materials.unwrap()[row]);
    }
    ASSERT_EQ(taken.size(), 3U);
    for (const auto &[w, rows] : taken) {
        EXPECT_EQ(rows.size(), 1U) << "world " << w;
    }
    EXPECT_NE(*taken[0].begin(), *taken[1].begin());
    EXPECT_NE(*taken[-1].begin(), *taken[0].begin());
    EXPECT_NE(*taken[-1].begin(), *taken[1].begin());
    const auto released = system_->release(access);
    ASSERT_TRUE(released) << released.unwrap_err();
}

TEST_P(PhysicsSystemTest, TheMaterialsMeasureTheConeATierMustStepAndATierFileNamesTheConeItsStepsWereCookedFor) {
    const Entity box = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.15));
    collide(box, geometry::Box3f(Eigen::Vector3f::Constant(0.1f)));
    PhysicsSystem::Context access(world_);
    const auto cone = [&]() {
        const auto measured = system_->measure(access);
        EXPECT_TRUE(measured) << measured.unwrap_err();
        return measured ? measured.unwrap().cone : 0U;
    };
    EXPECT_EQ(cone(), 3U);
    ContactMaterial spinning;
    spinning.torsional_friction = 0.01;
    ground(spinning);
    EXPECT_EQ(cone(), 4U);
    ContactMaterial rolling;
    rolling.rolling_friction = 0.01;
    collide(rigidBody(Eigen::Vector3d(1.0, 0.0, 0.15)), geometry::Sphere3f(0.1f), rolling);
    EXPECT_EQ(cone(), 6U);

    const std::filesystem::path cooked(VERNON_PHYSICS_COOKED_ASSETS);
    auto text = utils::readFile(cooked / "builtin" / "physics" / "world_tiers.json");
    ASSERT_TRUE(text) << text.unwrap_err();
    nlohmann::json file = nlohmann::json::parse(text.unwrap());
    ASSERT_EQ(file.at("cone"), 6);
    file["cone"] = 3;
    const std::filesystem::path narrow =
        std::filesystem::temp_directory_path() / ("vernon_cone3_" + GetParam().name + ".tiers.json");
    {
        std::ofstream out(narrow);
        out << file.dump();
    }
    const auto used = system_->useTiers(narrow);
    ASSERT_TRUE(used) << used.unwrap_err();
    const auto held = system_->hold(access, 0.01);
    std::filesystem::remove(narrow);
    ASSERT_FALSE(held);
    EXPECT_NE(held.unwrap_err().find("cones of 3 rows"), std::string::npos) << held.unwrap_err();
}

TEST_P(PhysicsSystemTest, AFreeLinkTumblingAboutItsOffsetCenterFallsStraightAndKeepsItsSpin) {
    const Entity root = place(Eigen::Vector3d(0.0, 0.0, 10.0));
    const Eigen::Vector3d center(0.2, 0.0, 0.0);
    const Entity body = link(root, "body", BodyInertia{1.0, Eigen::Vector3d(1e-3, 5e-3, 5e-3).asDiagonal(), center});
    ASSERT_TRUE(articulate(world_, root, {body}));
    // Spinning about y through the center of mass: the floating joint's twist is angular then linear, in the link's
    // frame at its origin, which circles the still center.
    const Eigen::Vector3d spin(0.0, 10.0, 0.0);
    Articulation state = articulation(root);
    state.v.head<3>() = spin;
    state.v.segment<3>(3) = -spin.cross(center);
    ASSERT_TRUE(world_.set(root, state));

    for (int i = 0; i < 1000; ++i) {
        step(0.001);
    }
    // Free fall moves the center of mass straight down whatever the spin. Stepping the origin along its tangent as it
    // circles the center drifts the center by (w h)^2 r / 2 a step, a centimeter here.
    const Rigid world_pose = pose(root) * pose(body);
    const Eigen::Vector3d at = world_pose.linear() * center + world_pose.translation();
    EXPECT_NEAR(at.x(), 0.2, 0.02);
    EXPECT_NEAR(at.y(), 0.0, std::max(1e-9, 10.0 * exact()));
    EXPECT_NEAR(articulation(root).v.head<3>().norm(), 10.0, std::max(1e-6, 100.0 * exact()));
}

TEST_P(PhysicsSystemTest, AFloatingLinkOfATurnedRootFallsAndRestsOnTheGround) {
    ground();
    const Entity root = world_.create();
    const Rotation quarter =
        Rotation::from(Eigen::AngleAxisd(EIGEN_PI / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix()).unwrap();
    ASSERT_TRUE(world_.emplace(root, ParentFromLocal{{}, Rigid::from(quarter, Eigen::Vector3d(1, 2, 0)).unwrap()}));
    const Entity box = link(root, "box", BodyInertia{1.0, Eigen::Matrix3d::Identity() / 6.0}, Eigen::Vector3d(0, 0, 1));
    collide(box, geometry::Box3f(Eigen::Vector3f::Constant(0.2f)));
    ASSERT_TRUE(articulate(world_, root, {box}));

    const f64 time_step = 0.01;
    for (int i = 0; i < 10; ++i) {
        step(time_step);
    }
    // Its velocity is its twist in its own frame, whose z is the world's.
    EXPECT_NEAR(articulation(root).v(5), -gravity_acc * 10 * time_step, 1e-3);
    for (int i = 0; i < 140; ++i) {
        step(time_step);
    }
    const Rigid world_pose = pose(root) * pose(box);
    EXPECT_NEAR(world_pose.translation().x(), 1.0, 1e-3);
    EXPECT_NEAR(world_pose.translation().y(), 2.0, 1e-3);
    EXPECT_NEAR(world_pose.translation().z(), 0.1, 0.01);
    EXPECT_TRUE(world_pose.linear().isApprox(quarter.matrix(), 1e-3)) << world_pose.linear();
    EXPECT_LT(articulation(root).v.norm(), 0.05);
}

TEST_P(PhysicsSystemTest, AChainWiderThanTheSmallestClassTakesALargerTierAndLeavesIt) {
    const Entity root = place(Eigen::Vector3d(0, 0, 5));
    Entity parent = root;
    std::vector<Entity> links;
    for (int i = 0; i < 20; ++i) {
        const Entity hinge =
            joint(parent, "hinge" + std::to_string(i), kinematics::RevoluteJointParam(Eigen::Vector3f::UnitY()),
                  JointDynamics{0.1}, Eigen::Vector3d(0, 0, i == 0 ? 0.0 : -0.1));
        parent = link(hinge, "link" + std::to_string(i),
                      BodyInertia{0.1, Eigen::Matrix3d::Identity() * 1e-4, Eigen::Vector3d(0, 0, -0.05)});
        links.push_back(parent);
    }
    ASSERT_TRUE(articulate(world_, root, links));
    world_.write<Articulation>(root)->get().q(0) = 0.3;
    for (int i = 0; i < 20; ++i) {
        step(0.01);
    }
    ASSERT_TRUE(system_->tier());
    EXPECT_EQ(system_->tier()->bodies, 32U) << "20 links take the 32-lane class";
    EXPECT_TRUE(articulation(root).q.allFinite());
    EXPECT_LT(articulation(root).q(0), 0.3) << "the chain swings down";

    const Entity ball = rigidBody(Eigen::Vector3d(0, 0, 10));
    ASSERT_TRUE(world_.remove<Articulation>(root));
    step(0.01);
    ASSERT_TRUE(system_->tier());
    EXPECT_EQ(system_->tier()->bodies, 16U);
    EXPECT_EQ(system_->rows().bodyCount(), 1U);
    EXPECT_LT(motion(ball).linear_velocity.z(), 0.0);
}

/// test_equalities.py's parallelogram: two cranks half a meter long hanging a meter apart about y from the root, and a
/// coupler a meter long from the first's end. MuJoCo's reference weights of it, with armature 0.02 on the crank, are
/// its `body_invweight0`, `dof_invweight0` and `tendon_invweight0`.
class ParallelogramTest : public PhysicsSystemTest {
protected:
    struct Parallelogram {
        Entity root;
        Entity crank;
        Entity coupler;
        Entity follower;
    };

    Parallelogram parallelogram(bool coupled = true, f64 armature = 0.0) {
        Parallelogram made;
        made.root = place(Eigen::Vector3d::Zero());
        const kinematics::RevoluteJointParam about_y(Eigen::Vector3f::UnitY());
        const BodyInertia hanging{0.5, Eigen::Vector3d(0.01, 0.01, 0.001).asDiagonal(), Eigen::Vector3d(0, 0, -0.25)};
        made.crank =
            link(joint(made.root, "crank", about_y, JointDynamics{0.0, 0.0, 0.0, 0.0, armature}), "crank", hanging);
        std::vector<Entity> links{made.crank};
        if (coupled) {
            made.coupler =
                link(joint(made.crank, "coupler", about_y, {}, Eigen::Vector3d(0, 0, -0.5)), "coupler",
                     BodyInertia{1.0, Eigen::Vector3d(0.001, 0.08, 0.08).asDiagonal(), Eigen::Vector3d(0.5, 0, 0)});
            links.push_back(made.coupler);
        }
        made.follower = link(joint(made.root, "follower", about_y, {}, Eigen::Vector3d(1, 0, 0)), "follower", hanging);
        links.push_back(made.follower);
        EXPECT_TRUE(articulate(world_, made.root, links));
        return made;
    }

    /// The configuration index of the joint named `name`.
    Eigen::Index coordinate(Entity root, const std::string &name) const {
        const kinematics::KinematicGraph &graph = articulation(root).model->kinematicGraph();
        for (int bone = 1; bone < graph.boneCount(); ++bone) {
            if (graph.jointName(bone) == name) {
                return graph.stateOffset(bone).first;
            }
        }
        ADD_FAILURE() << "no joint " << name;
        return 0;
    }
};

TEST_P(ParallelogramTest, ARowsReferenceWeightsAreMuJoCosInvweight0) {
    const Parallelogram made = parallelogram(true, 0.02);
    const Articulation &held = articulation(made.root);
    const kinematics::KinematicGraph &graph = held.model->kinematicGraph();
    std::vector<BoneDrive> drives(graph.boneCount());
    for (int bone = 1; bone < graph.boneCount(); ++bone) {
        drives[bone].dynamics = world_.get<Joint>(held.joints.at(bone))->get().dynamics;
    }
    ArticulationConstraints constraints;
    constraints.tendons.push_back({"t", {{"crank", 1.0}, {"coupler", -2.0}}, none, 0.0, {}, 0.0, 0.0, none});
    constraints.couplings.push_back({Coupling::Kind::Joint, "crank", std::string("follower")});
    auto built = buildTreeRow(held, drives, kinematics::JointPose{}, &constraints);
    ASSERT_TRUE(built) << built.unwrap_err();
    const TreeRow &row = built.unwrap();
    const std::map<std::string, std::array<f64, 2>> invweight0{{"crank", {0.06693440428380189, 1.0709504685408302}},
                                                               {"coupler", {0.52026286966046, 1.0101010101010102}},
                                                               {"follower", {0.5050505050505051, 8.080808080808081}}};
    ASSERT_EQ(row.weights.size(), 3U * tree::weight_fields);
    for (usize k = 0; k < row.links.size(); ++k) {
        const std::array<f64, 2> &expected = invweight0.at(graph.boneName(row.links[k].bone));
        EXPECT_NEAR(row.weights[(k * tree::weight_fields) + 0], expected[0], 1e-12 * expected[0]);
        EXPECT_NEAR(row.weights[(k * tree::weight_fields) + 1], expected[1], 1e-12 * expected[1]);
    }
    const f64 tendon = 41.03687477181453;
    EXPECT_NEAR(row.tendon_fields[tree::tendon_weight], tendon, 1e-12 * tendon);
    const f64 coupling = 3.2128514056224904 + 24.242424242424242;
    EXPECT_NEAR(row.coupling_fields[tree::coupling_weight], coupling, 1e-12 * coupling);
}

TEST_P(ParallelogramTest, AConnectClosesTheParallelogramAsItSwings) {
    const Parallelogram made = parallelogram();
    ArticulationConstraints constraints;
    constraints.loops.push_back({LoopConstraint::Kind::Ball, "coupler", std::string("follower"),
                                 Rigid::from(Rotation{}, Eigen::Vector3d(1, 0, 0)).unwrap(),
                                 Rigid::from(Rotation{}, Eigen::Vector3d(0, 0, -0.5)).unwrap(), none});
    ASSERT_TRUE(world_.emplace(made.root, std::move(constraints)));
    Articulation &start = world_.write<Articulation>(made.root)->get();
    start.q(coordinate(made.root, "crank")) = 0.4;
    start.q(coordinate(made.root, "coupler")) = -0.4;
    start.q(coordinate(made.root, "follower")) = 0.4;
    const auto turn = [](f64 angle, const Eigen::Vector3d &point) {
        return Eigen::Vector3d(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitY()) * point);
    };
    f64 lowest = 0.4;
    f64 gap = 0.0;
    for (int i = 0; i < 200; ++i) {
        step(0.002);
        const Eigen::VectorXd &q = articulation(made.root).q;
        const f64 crank = q(coordinate(made.root, "crank"));
        const Eigen::Vector3d end =
            turn(crank, Eigen::Vector3d(0, 0, -0.5) + turn(q(coordinate(made.root, "coupler")), {1, 0, 0}));
        const Eigen::Vector3d tip =
            Eigen::Vector3d(1, 0, 0) + turn(q(coordinate(made.root, "follower")), Eigen::Vector3d(0, 0, -0.5));
        gap = std::max(gap, (end - tip).norm());
        lowest = std::min(lowest, crank);
    }
    EXPECT_LT(lowest, 0.0) << "the parallelogram swings through the bottom";
    EXPECT_LT(gap, 1e-3) << "the connect holds the coupler's end on the follower's";
}

TEST_P(ParallelogramTest, AJointCouplingAndATendonLimitHoldTheCranks) {
    const Parallelogram made = parallelogram(false);
    ArticulationConstraints constraints;
    constraints.tendons.push_back({"swing", {{"crank", 1.0}}, Interval{-0.1, 0.1}, 0.0, {}, 0.0, 0.0, none});
    constraints.couplings.push_back(
        {Coupling::Kind::Joint, "follower", std::string("crank"), {0.0, 0.5, 0.0, 0.0, 0.0}, none});
    ASSERT_TRUE(world_.emplace(made.root, std::move(constraints)));
    Articulation &start = world_.write<Articulation>(made.root)->get();
    start.v(coordinate(made.root, "crank")) = 3.0;
    start.v(coordinate(made.root, "follower")) = 1.5;
    f64 widest = 0.0;
    f64 slip = 0.0;
    for (int i = 0; i < 200; ++i) {
        step(0.002);
        const Eigen::VectorXd &q = articulation(made.root).q;
        const f64 crank = q(coordinate(made.root, "crank"));
        widest = std::max(widest, std::abs(crank));
        slip = std::max(slip, std::abs(q(coordinate(made.root, "follower")) - (0.5 * crank)));
    }
    EXPECT_GT(widest, 0.09) << "the crank swings out to the tendon's limit";
    EXPECT_LT(widest, 0.1 + 2e-3) << "and no further";
    EXPECT_LT(slip, 1e-3) << "the follower turns half the crank's angle";
}

/// The signed distance from `point` to a box of `half` extents at `pose`.
f64 boxDistance(const Eigen::Vector3d &point, const Rigid &pose, const Eigen::Vector3d &half) {
    const Eigen::Vector3d q = (pose.linear().transpose() * (point - pose.translation())).cwiseAbs() - half;
    return q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
}

Eigen::Matrix3d boxInertia(f64 mass, const Eigen::Vector3d &half) {
    const Eigen::Vector3d s = half.cwiseProduct(half);
    return (mass / 3.0 * Eigen::Vector3d(s.y() + s.z(), s.x() + s.z(), s.x() + s.y())).asDiagonal();
}

/// test_contacts.py's incline gate on every device's step: at 0.9 of the friction angle's tangent a box holds over two
/// seconds, at 1.1 it slides at `g (sin a - mu cos a)`.
TEST_P(PhysicsSystemTest, ABoxOnAnInclineHoldsBelowItsFrictionAngleAndSlidesAboveIt) {
    const f64 mu = 0.5;
    ContactMaterial rough;
    rough.static_friction = mu;
    rough.dynamic_friction = mu;
    struct Incline {
        f64 angle;
        Entity box;
        Eigen::Vector3d downhill;
    };
    std::vector<Incline> inclines;
    for (const f64 share : {0.9, 1.1}) {
        const f64 angle = std::atan(share * mu);
        const Eigen::Matrix3d turned = Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitY()).toRotationMatrix();
        const Rotation rotation = Rotation::from(turned).unwrap();
        const Eigen::Vector3d normal = turned.col(2);
        const Eigen::Vector3d offset(0.0, 3.0 * static_cast<f64>(inclines.size()), 0.0);
        const Entity slope = scene_->create();
        ASSERT_TRUE(scene_->emplace(slope, ParentFromLocal{{}, Rigid::from(rotation, offset - 0.5 * normal).unwrap()}));
        collide(slope, geometry::Box3f(Eigen::Vector3f(4.0f, 2.0f, 1.0f)), rough);
        const Entity box = scene_->create();
        ASSERT_TRUE(scene_->emplace(box, ParentFromLocal{{}, Rigid::from(rotation, offset + 0.1 * normal).unwrap()}));
        ASSERT_TRUE(scene_->emplace(box, BodyInertia{1.0, boxInertia(1.0, Eigen::Vector3d::Constant(0.1))}));
        ASSERT_TRUE(scene_->emplace(box, RigidMotion{}));
        collide(box, geometry::Box3f(Eigen::Vector3f::Constant(0.2f)), rough);
        inclines.push_back({angle, box, turned.col(0)});
    }
    const f64 dt = 0.005;
    for (int i = 0; i < 20; ++i) {
        step(dt);
    }
    std::vector<Eigen::Vector3d> start;
    std::vector<f64> speed;
    for (const Incline &incline : inclines) {
        start.push_back(pose(incline.box).translation());
        speed.push_back(motion(incline.box).linear_velocity.dot(incline.downhill));
    }
    const int steps = 400;
    for (int i = 0; i < steps; ++i) {
        step(dt);
    }
    const Incline &holding = inclines[0];
    EXPECT_LT(std::abs((pose(holding.box).translation() - start[0]).dot(holding.downhill)), 1e-4)
        << "below its friction angle the box holds";
    const Incline &sliding = inclines[1];
    const f64 accelerated = motion(sliding.box).linear_velocity.dot(sliding.downhill) - speed[1];
    const f64 expected = gravity_acc * (std::sin(sliding.angle) - (mu * std::cos(sliding.angle))) * steps * dt;
    EXPECT_NEAR(accelerated, expected, 0.03 * expected) << "above it the box slides at the kinetic friction";
}

/// test_equalities.py's connect over ten seconds of swinging: the loop's drift stays bounded and its rows take no
/// more of the swing than the step's own damping.
TEST_P(ParallelogramTest, AConnectHoldsTheParallelogramForTenSecondsWithoutDrift) {
    const Parallelogram made = parallelogram();
    ArticulationConstraints constraints;
    constraints.loops.push_back({LoopConstraint::Kind::Ball, "coupler", std::string("follower"),
                                 Rigid::from(Rotation{}, Eigen::Vector3d(1, 0, 0)).unwrap(),
                                 Rigid::from(Rotation{}, Eigen::Vector3d(0, 0, -0.5)).unwrap(), none});
    ASSERT_TRUE(world_.emplace(made.root, std::move(constraints)));
    Articulation &start = world_.write<Articulation>(made.root)->get();
    start.q(coordinate(made.root, "crank")) = 0.4;
    start.q(coordinate(made.root, "coupler")) = -0.4;
    start.q(coordinate(made.root, "follower")) = 0.4;
    const auto turn = [](f64 angle, const Eigen::Vector3d &point) {
        return Eigen::Vector3d(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitY()) * point);
    };
    const f64 dt = 0.005;
    const int steps = 2000;
    f64 gap = 0.0;
    f64 last_swing = 0.0;
    for (int i = 0; i < steps; ++i) {
        step(dt);
        const Eigen::VectorXd &q = articulation(made.root).q;
        const f64 crank = q(coordinate(made.root, "crank"));
        const Eigen::Vector3d end =
            turn(crank, Eigen::Vector3d(0, 0, -0.5) + turn(q(coordinate(made.root, "coupler")), {1, 0, 0}));
        const Eigen::Vector3d tip =
            Eigen::Vector3d(1, 0, 0) + turn(q(coordinate(made.root, "follower")), Eigen::Vector3d(0, 0, -0.5));
        gap = std::max(gap, (end - tip).norm());
        if (i >= steps - 400) {
            last_swing = std::max(last_swing, std::abs(crank));
        }
    }
    EXPECT_LT(gap, 1e-3) << "the connect holds the coupler's end on the follower's";
    EXPECT_GT(last_swing, 0.3) << "the parallelogram still swings";
}

/// The hammock and curtain prefabs' cloths are coupling.py's tests' scenes (test_coupling.py), so the System's
/// coupling holds to what those check; f32 widens the momentum balances.
TEST_P(PhysicsSystemTest, ABoxDroppedOnAHammockComesToRestOnIt) {
    const Eigen::Vector3d half = Eigen::Vector3d::Constant(0.05);
    const f64 mass = 0.2;
    const Entity box = place(Eigen::Vector3d(0.0, 0.0, 0.1));
    ASSERT_TRUE(world_.emplace(box, BodyInertia{mass, boxInertia(mass, half)}));
    ASSERT_TRUE(world_.emplace(box, RigidMotion{}));
    collide(box, geometry::Box3f((2.0 * half).cast<f32>()));
    const Entity hammock = this->hammock();
    const f64 dt = 1.0 / 60.0;
    f64 nearest = std::numeric_limits<f64>::infinity();
    std::vector<f64> heights;
    std::vector<f64> pushes;
    for (int i = 0; i < 200; ++i) {
        ASSERT_NO_FATAL_FAILURE(step(dt));
        const DeformableState &state = world_.get<DeformableState>(hammock)->get();
        ASSERT_EQ(state.positions.size(), 17U * 17U);
        ASSERT_EQ(state.colliders, std::vector<Entity>{box});
        for (const Eigen::Vector3d &point : state.positions) {
            nearest = std::min(nearest, boxDistance(point, pose(box), half));
        }
        heights.push_back(pose(box).translation().z());
        pushes.push_back(state.reactions[0][5] / dt);
    }
    EXPECT_GT(nearest, 0.0) << "no particle enters the box";
    EXPECT_LT((pose(box).linear() - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff(), 2e-3);
    const auto settled = heights.end() - 50;
    const auto [low, high] = std::minmax_element(settled, heights.end());
    EXPECT_GT(*low, -0.2);
    EXPECT_LT(*high, 0.05);
    EXPECT_LT(*high - *low, 3e-3) << "the box settles";
    const f64 push = std::accumulate(pushes.end() - 50, pushes.end(), 0.0) / 50.0;
    const f64 balance = GetParam().device == backend::DeviceRole::Host ? 0.02 : 0.05;
    EXPECT_NEAR(push, mass * gravity_acc, balance * mass * gravity_acc) << "the cloth bears the box's weight";
    const DeformablePools *pools = system_->deformablePools();
    ASSERT_NE(pools, nullptr);
    ASSERT_TRUE(pools->validate()) << pools->validate().unwrap_err();
}

TEST_P(PhysicsSystemTest, AHingedArmSweepingThroughACurtainLosesTheAngularMomentumTheClothTakes) {
    const Eigen::Vector3d half(0.3, 0.03, 0.05);
    const f64 mass = 2.0;
    const Eigen::Vector3d hinge_at(0.0, 0.0, 0.1);
    const Entity root = place(Eigen::Vector3d::Zero());
    const Entity hinge = joint(root, "hinge", kinematics::RevoluteJointParam(Eigen::Vector3f::UnitZ()), {}, hinge_at);
    const Entity arm = link(hinge, "arm", BodyInertia{mass, boxInertia(mass, half), Eigen::Vector3d(0.3, 0.0, 0.0)});
    const Entity bar = place(Eigen::Vector3d(0.3, 0.0, 0.0), arm);
    collide(bar, geometry::Box3f((2.0 * half).cast<f32>()));
    ASSERT_TRUE(articulate(world_, root, {arm}));
    world_.write<Articulation>(root)->get().v(0) = 2.0;
    const Entity curtain = deformable("curtain", "curtain", {{"top", {0.15, 0.25, 0.25}, {0.55, 0.25, 0.25}, {}, 0.0}});
    const f64 dt = 1.0 / 60.0;
    f64 nearest = std::numeric_limits<f64>::infinity();
    std::vector<f64> speeds;
    std::vector<f64> swings;
    bool met = false;
    for (int i = 0; i < 40; ++i) {
        ASSERT_NO_FATAL_FAILURE(step(dt));
        const DeformableState &state = world_.get<DeformableState>(curtain)->get();
        // The bar starts clear of the curtain, which meets it once it sweeps near.
        ASSERT_LE(state.colliders.size(), 1U);
        if (state.colliders.empty()) {
            speeds.push_back(articulation(root).v(0));
            swings.push_back(0.0);
            continue;
        }
        ASSERT_EQ(state.colliders[0], bar);
        met = true;
        const Rotation turned =
            Rotation::from(Eigen::AngleAxisd(articulation(root).q(0), Eigen::Vector3d::UnitZ()).toRotationMatrix())
                .unwrap();
        const Rigid frame = Rigid::from(turned, hinge_at + turned.matrix() * Eigen::Vector3d(0.3, 0.0, 0.0)).unwrap();
        for (const Eigen::Vector3d &point : state.positions) {
            nearest = std::min(nearest, boxDistance(point, frame, half));
        }
        const Eigen::Matrix<f64, 6, 1> &impulse = state.reactions[0];
        const Eigen::Vector3d force = impulse.tail<3>();
        swings.push_back(impulse[2] + (frame.translation() - hinge_at).cross(force).z());
        speeds.push_back(articulation(root).v(0));
    }
    const std::vector<Eigen::Vector3d> &points = world_.get<DeformableState>(curtain)->get().positions;
    f64 mean_y = 0.0;
    for (const Eigen::Vector3d &point : points) {
        mean_y += point.y() / static_cast<f64>(points.size());
    }
    EXPECT_TRUE(met);
    EXPECT_GT(nearest, 0.0) << "no particle enters the bar";
    EXPECT_GT(mean_y, 0.25 + 0.02) << "the bar pushes the curtain aside";
    EXPECT_LT(speeds.back(), 1.9);
    // A link takes its reactions within the step through its articulation's system.
    const f64 moment = boxInertia(mass, half)(2, 2) + mass * 0.3 * 0.3;
    const f64 taken = std::accumulate(swings.begin(), swings.end(), 0.0);
    const f64 balance = GetParam().device == backend::DeviceRole::Host ? 0.03 : 0.05;
    EXPECT_NEAR(moment * (speeds.back() - 2.0), taken, balance * std::abs(taken));
}

TEST_P(PhysicsSystemTest, TwoSelfCollidingDeformablesRestOneOnTheOther) {
    // A free sheet dropped 5 cm onto the hammock's, a third of a cell aside so that their vertices do not align.
    const Entity lower = hammock();
    world_.write<Deformable>(lower)->get().self_contact = true;
    const Entity upper = place(Eigen::Vector3d(0.0125, 0.0125, 0.05));
    Deformable made = world_.get<Deformable>(lower)->get();
    ASSERT_TRUE(world_.emplace(upper, std::move(made)));
    for (int i = 0; i < 90; ++i) {
        ASSERT_NO_FATAL_FAILURE(step(1.0 / 60.0));
    }
    const std::vector<Eigen::Vector3d> &below = world_.get<DeformableState>(lower)->get().positions;
    const std::vector<Eigen::Vector3d> &above = world_.get<DeformableState>(upper)->get().positions;
    // Over the hammock's middle the free sheet lies on it: above its nearest vertex, within a few contact radii.
    usize checked = 0;
    for (const Eigen::Vector3d &point : above) {
        ASSERT_TRUE(point.allFinite());
        if (point.head<2>().cwiseAbs().maxCoeff() > 0.2) {
            continue;
        }
        const auto nearest =
            std::min_element(below.begin(), below.end(), [&](const Eigen::Vector3d &a, const Eigen::Vector3d &b) {
                return (a - point).head<2>().squaredNorm() < (b - point).head<2>().squaredNorm();
            });
        EXPECT_GT(point.z(), nearest->z()) << "the free sheet rests on the hammock, not through it";
        EXPECT_LT(point.z(), nearest->z() + 0.03) << "the free sheet lies on the hammock";
        ++checked;
    }
    EXPECT_GT(checked, 100U);
}

TEST_P(PhysicsSystemTest, ADeformableMeetsTheCollidersNearItAndRestsOnThePlaneBelowIt) {
    const Entity ball = rigidBody(Eigen::Vector3d(0.1, 0.0, 0.08), 0.2);
    collide(ball, geometry::Sphere3f(0.05f));
    const Entity far = rigidBody(Eigen::Vector3d(5.0, 0.0, 0.08), 0.2);
    collide(far, geometry::Sphere3f(0.05f));
    const f64 floor = -0.03;
    collide(place(Eigen::Vector3d(0.0, 0.0, floor)),
            geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()));
    const Entity hammock = this->hammock();
    f64 lowest = std::numeric_limits<f64>::infinity();
    f64 nearest = std::numeric_limits<f64>::infinity();
    for (int i = 0; i < 120; ++i) {
        ASSERT_NO_FATAL_FAILURE(step(1.0 / 60.0));
        const DeformableState &state = world_.get<DeformableState>(hammock)->get();
        ASSERT_EQ(state.colliders, std::vector<Entity>{ball}) << "the far ball and the plane are no colliders";
        for (const Eigen::Vector3d &point : state.positions) {
            lowest = std::min(lowest, point.z());
            nearest = std::min(nearest, (point - pose(ball).translation()).norm() - 0.05);
        }
    }
    EXPECT_GT(lowest, floor - 1e-3) << "the cloth rests on the plane, its ground";
    EXPECT_GT(nearest, -1e-3) << "no particle enters the ball";

    Deformable missing = world_.get<Deformable>(hammock)->get();
    missing.derivation = asset::AssetId("physics/prefabs/missing/derived/sheet");
    ASSERT_TRUE(world_.set(hammock, std::move(missing)));
    const auto failed = tryStep(1.0 / 60.0);
    ASSERT_TRUE(failed.is_err());
    EXPECT_NE(failed.unwrap_err().find("missing"), std::string::npos) << failed.unwrap_err();
}

TEST_P(PhysicsSystemTest, ADeformableHeldToABodyFallsWithItWithoutMeetingItAndSpawnsAgainWhenItChanges) {
    // The curtain's top edge (z = 0.25 at rest) lies within the falling beam's box, which carries it.
    const Eigen::Vector3d half(0.3, 0.05, 0.05);
    const Entity beam = rigidBody(Eigen::Vector3d(0.35, 0.25, 0.25), 1.0);
    collide(beam, geometry::Box3f((2.0 * half).cast<f32>()));
    const Entity curtain =
        deformable("curtain", "curtain", {{"top", {0.15, 0.25, 0.25}, {0.55, 0.25, 0.25}, beam, 0.0}});
    auto derived = asset::AssetService::load<DerivedDeformableAsset>(world_.get<Deformable>(curtain)->get().derivation);
    ASSERT_TRUE(derived) << derived.unwrap_err();
    const std::vector<Eigen::Vector3d> &rest = derived.unwrap()->rest;
    std::vector<u32> top;
    u32 bottom = 0;
    for (u32 v = 0; v < rest.size(); ++v) {
        if (std::abs(rest[v].z() - 0.25) < 1e-9) {
            top.push_back(v);
        }
        bottom = rest[v].z() < rest[bottom].z() ? v : bottom;
    }
    ASSERT_EQ(top.size(), 13U);
    const Rigid held_from = pose(beam);
    const f64 dt = 1.0 / 60.0;
    for (int i = 0; i < 30; ++i) {
        ASSERT_NO_FATAL_FAILURE(step(dt));
    }
    const DeformableState &state = world_.get<DeformableState>(curtain)->get();
    ASSERT_EQ(state.colliders, std::vector<Entity>{beam}) << "the held collider takes the first slot";
    EXPECT_LT(pose(beam).translation().z(), 0.25 - 0.5) << "the beam falls";
    const Rigid carried = pose(beam) * held_from.inverse();
    for (const u32 v : top) {
        EXPECT_LT((state.positions[v] - carried.mapPoint(rest[v])).norm(), std::max(1e-6, 100.0 * exact()))
            << "held vertex " << v;
    }
    for (const Eigen::Vector3d &point : state.positions) {
        ASSERT_TRUE(point.allFinite());
    }
    const DeformablePools *pools = system_->deformablePools();
    ASSERT_NE(pools, nullptr);
    ASSERT_TRUE(pools->validate()) << pools->validate().unwrap_err();

    world_.write<Deformable>(curtain)->get().drag = 2.0;
    ASSERT_NO_FATAL_FAILURE(step(dt));
    const DeformableState &again = world_.get<DeformableState>(curtain)->get();
    EXPECT_GT(again.positions[bottom].z(), rest[bottom].z() - 0.05) << "it spawns again at rest where it is placed";
    ASSERT_TRUE(pools->validate()) << pools->validate().unwrap_err();
}

TEST_P(PhysicsSystemTest, ADeformableStepsOncePerCouplingIntervalAndStillBearsTheBoxOnIt) {
    const Eigen::Vector3d half = Eigen::Vector3d::Constant(0.05);
    const f64 mass = 0.2;
    const Entity box = place(Eigen::Vector3d(0.0, 0.0, 0.1));
    ASSERT_TRUE(world_.emplace(box, BodyInertia{mass, boxInertia(mass, half)}));
    ASSERT_TRUE(world_.emplace(box, RigidMotion{}));
    collide(box, geometry::Box3f((2.0 * half).cast<f32>()));
    const Entity hammock = this->hammock();
    // Four rigid steps make up the default interval of 1/60 s.
    const f64 dt = 1.0 / 240.0;
    const f64 interval = 4.0 * dt;
    std::vector<Eigen::Vector3d> last;
    std::vector<f64> heights;
    std::vector<f64> pushes;
    for (int i = 0; i < 4 * 200; ++i) {
        ASSERT_NO_FATAL_FAILURE(step(dt));
        const bool closes = i % 4 == 3;
        const auto state = world_.get<DeformableState>(hammock);
        ASSERT_EQ(static_cast<bool>(state), i >= 3) << "the first interval closes on the fourth step";
        if (!state) {
            continue;
        }
        if (!closes) {
            ASSERT_EQ(state->get().positions, last) << "the cloth holds still within an interval";
            continue;
        }
        last = state->get().positions;
        heights.push_back(pose(box).translation().z());
        pushes.push_back(state->get().reactions[0][5] / interval);
    }
    const auto settled = heights.end() - 50;
    const auto [low, high] = std::minmax_element(settled, heights.end());
    EXPECT_GT(*low, -0.2);
    EXPECT_LT(*high, 0.05);
    EXPECT_LT(*high - *low, 3e-3) << "the box settles";
    const f64 push = std::accumulate(pushes.end() - 50, pushes.end(), 0.0) / 50.0;
    const f64 balance = GetParam().device == backend::DeviceRole::Host ? 0.02 : 0.05;
    EXPECT_NEAR(push, mass * gravity_acc, balance * mass * gravity_acc) << "the cloth bears the box's weight";
}

TEST_P(PhysicsSystemTest, ColliderThatComesOrGoesWithinACouplingIntervalLeavesTheDeformableStepping) {
    const Entity ball = rigidBody(Eigen::Vector3d(0.1, 0.0, 0.08), 0.2);
    collide(ball, geometry::Sphere3f(0.05f));
    const Entity hammock = this->hammock();
    const f64 dt = 1.0 / 240.0;
    for (int i = 0; i < 4; ++i) {
        ASSERT_NO_FATAL_FAILURE(step(dt));
    }
    ASSERT_EQ(world_.get<DeformableState>(hammock)->get().colliders, std::vector<Entity>{ball});
    // Within the next interval the ball goes and another body comes, which packs the rows anew.
    ASSERT_NO_FATAL_FAILURE(step(dt));
    ASSERT_TRUE(world_.destroy(ball));
    const Entity other = rigidBody(Eigen::Vector3d(-0.1, 0.0, 0.08), 0.2);
    collide(other, geometry::Sphere3f(0.05f));
    for (int i = 0; i < 3; ++i) {
        ASSERT_NO_FATAL_FAILURE(step(dt));
    }
    const DeformableState &closed = world_.get<DeformableState>(hammock)->get();
    EXPECT_EQ(closed.colliders, std::vector<Entity>{ball}) << "an interval meets the colliders it opened with";
    for (const Eigen::Vector3d &point : closed.positions) {
        ASSERT_TRUE(point.allFinite());
    }
    for (int i = 0; i < 4; ++i) {
        ASSERT_NO_FATAL_FAILURE(step(dt));
    }
    EXPECT_EQ(world_.get<DeformableState>(hammock)->get().colliders, std::vector<Entity>{other});
}

/// A sand bed filling x in [-0.54, 0.54], y in [-0.3, 0.3] and z in [0, 0.12] on the default grid, its top points'
/// centers 7.5 mm below its top. Its interval is the rigid step.
constexpr f64 bed_top = 0.12;
constexpr f64 sand_step = 0.005;

Continuum sandBed() {
    return Continuum{geometry::Box3f(Eigen::Vector3f(1.08f, 0.6f, 0.12f)), asset::AssetId("physics/materials/sand"),
                     Eigen::Vector3d::Zero()};
}

TEST_P(PhysicsSystemTest, ABoxDroppedOnASandBedComesToRestOnIt) {
    const Eigen::Vector3d half = Eigen::Vector3d::Constant(0.06);
    const f64 mass = 1.0;
    const Entity box = place(Eigen::Vector3d(0.0, 0.0, bed_top + half.z() + 0.005));
    ASSERT_TRUE(world_.emplace(box, BodyInertia{mass, boxInertia(mass, half)}));
    ASSERT_TRUE(world_.emplace(box, RigidMotion{}));
    collide(box, geometry::Box3f((2.0 * half).cast<f32>()));
    collide(place(Eigen::Vector3d::Zero()),
            geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()));
    const Entity bed = place(Eigen::Vector3d(0.0, 0.0, bed_top / 2.0));
    ASSERT_TRUE(world_.emplace(bed, sandBed()));
    std::vector<f64> heights;
    std::vector<f64> pushes;
    for (int i = 0; i < 60; ++i) {
        step(sand_step);
        const ContinuumState &state = world_.get<ContinuumState>(bed)->get();
        ASSERT_EQ(state.kinds->size(), state.positions.size());
        heights.push_back(pose(box).translation().z());
        if (i >= 40) {
            ASSERT_EQ(state.colliders, std::vector<Entity>{box}) << "the plane is the bed's ground, no collider";
            pushes.push_back(state.reactions[0][5] / sand_step);
        } else {
            ASSERT_LE(state.colliders.size(), 1u) << "the box is a collider once within the sand's contact reach";
        }
    }
    const auto settled = heights.end() - 20;
    const auto [low, high] = std::minmax_element(settled, heights.end());
    // It sinks about 2 cm, as the foot on a slider does.
    EXPECT_GT(*low, bed_top + half.z() - 0.04) << "the sand holds the box up";
    EXPECT_LT(*high, bed_top + half.z() - 0.01) << "the box sinks into the sand";
    EXPECT_LT(*high - *low, 2e-3) << "the box settles";
    EXPECT_LT((pose(box).linear() - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff(), 2e-2);
    const f64 push = std::accumulate(pushes.begin(), pushes.end(), 0.0) / 20.0;
    EXPECT_NEAR(push, mass * gravity_acc, 0.03 * mass * gravity_acc) << "the sand bears the box's weight";
}

// A measurement, not a check (world.md, Real-time budget): run with --gtest_also_run_disabled_tests.
TEST_P(PhysicsSystemTest, DISABLED_ABoxRestingOnASandBedStepsInMeasuredTime) {
    const Eigen::Vector3d half = Eigen::Vector3d::Constant(0.06);
    const f64 mass = 1.0;
    const Entity box = place(Eigen::Vector3d(0.0, 0.0, bed_top + half.z() + 0.005));
    ASSERT_TRUE(world_.emplace(box, BodyInertia{mass, boxInertia(mass, half)}));
    ASSERT_TRUE(world_.emplace(box, RigidMotion{}));
    collide(box, geometry::Box3f((2.0 * half).cast<f32>()));
    collide(place(Eigen::Vector3d::Zero()),
            geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()));
    const Entity bed = place(Eigen::Vector3d(0.0, 0.0, bed_top / 2.0));
    ASSERT_TRUE(world_.emplace(bed, sandBed()));
    for (int i = 0; i < 40; ++i) {
        step(sand_step);
    }
    std::vector<f64> times;
    for (int i = 0; i < 60; ++i) {
        const auto start = std::chrono::steady_clock::now();
        step(sand_step);
        times.push_back(std::chrono::duration<f64, std::milli>(std::chrono::steady_clock::now() - start).count());
    }
    std::sort(times.begin(), times.end());
    const ContinuumState &state = world_.get<ContinuumState>(bed)->get();
    std::printf("[ timing ] %s: %zu points, %.2f ms median, %.2f ms least per %.0f ms step\n", GetParam().name.c_str(),
                state.positions.size(), times[times.size() / 2], times.front(), sand_step * 1e3);
    // Held, the steps queue on the device, so their time is the whole run's, waited for by the release.
    PhysicsSystem::Context access(world_);
    ASSERT_TRUE(system_->hold(access, sand_step));
    const int held_steps = 120;
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < held_steps; ++i) {
        const auto advanced = system_->advance(access);
        ASSERT_TRUE(advanced) << advanced.unwrap_err();
    }
    const auto finished = system_->heldBatch()->finish();
    ASSERT_TRUE(finished) << finished.unwrap_err();
    const f64 held = std::chrono::duration<f64, std::milli>(std::chrono::steady_clock::now() - start).count();
    ASSERT_TRUE(system_->release(access));
    std::printf("[ timing ] %s held: %.2f ms per %.0f ms step\n", GetParam().name.c_str(), held / held_steps,
                sand_step * 1e3);
}

TEST_P(PhysicsSystemTest, AFootOnASliderSinksIntoASandBedUntilTheSandBearsIt) {
    const Eigen::Vector3d half = Eigen::Vector3d::Constant(0.06);
    const f64 mass = 1.0;
    const Entity root = place(Eigen::Vector3d::Zero());
    const Entity slider = joint(root, "slider", kinematics::PrismaticJointParam(Eigen::Vector3f::UnitZ()), {},
                                Eigen::Vector3d(0.0, 0.0, bed_top + half.z() + 0.005));
    const Entity foot = link(slider, "foot", BodyInertia{mass, boxInertia(mass, half)});
    const Entity sole = place(Eigen::Vector3d::Zero(), foot);
    collide(sole, geometry::Box3f((2.0 * half).cast<f32>()));
    ASSERT_TRUE(articulate(world_, root, {foot}));
    collide(place(Eigen::Vector3d::Zero()),
            geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()));
    const Entity bed = place(Eigen::Vector3d(0.0, 0.0, bed_top / 2.0));
    ASSERT_TRUE(world_.emplace(bed, sandBed()));
    std::vector<f64> depths;
    std::vector<f64> pushes;
    for (int i = 0; i < 60; ++i) {
        step(sand_step);
        const ContinuumState &state = world_.get<ContinuumState>(bed)->get();
        depths.push_back(articulation(root).q(0));
        if (i >= 40) {
            ASSERT_EQ(state.colliders, std::vector<Entity>{sole});
            pushes.push_back(state.reactions[0][5] / sand_step);
        } else {
            ASSERT_LE(state.colliders.size(), 1u);
        }
    }
    const auto settled = depths.end() - 20;
    const auto [low, high] = std::minmax_element(settled, depths.end());
    EXPECT_GT(*low, -0.035) << "the sand holds the foot up";
    EXPECT_LT(*high, -0.005 - 0.01) << "the foot sinks into the sand";
    EXPECT_LT(*high - *low, 2e-3) << "the foot settles";
    EXPECT_LT(std::abs(articulation(root).v(0)), 0.05);
    const f64 push = std::accumulate(pushes.begin(), pushes.end(), 0.0) / 20.0;
    EXPECT_NEAR(push, mass * gravity_acc, 0.03 * mass * gravity_acc) << "the sand bears the foot's weight";
}

TEST_P(PhysicsSystemTest, TwoContinuaOfOneWorldMeetOnItsGrid) {
    collide(place(Eigen::Vector3d::Zero()),
            geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()));
    const Entity bed = place(Eigen::Vector3d(0.0, 0.0, bed_top / 2.0));
    ASSERT_TRUE(world_.emplace(bed, sandBed()));
    const f64 half = 0.06;
    const Entity heap = place(Eigen::Vector3d(0.0, 0.0, bed_top + half + 0.01));
    ASSERT_TRUE(world_.emplace(heap, Continuum{geometry::Box3f(Eigen::Vector3f::Constant(static_cast<f32>(2.0 * half))),
                                               asset::AssetId("physics/materials/sand"), Eigen::Vector3d::Zero()}));
    const auto lowest = [](const ContinuumState &state) {
        f64 low = std::numeric_limits<f64>::infinity();
        for (const Eigen::Vector3d &point : state.positions) {
            low = std::min(low, point.z());
        }
        return low;
    };
    step(sand_step);
    const usize heap_points = world_.get<ContinuumState>(heap)->get().positions.size();
    const usize bed_points = world_.get<ContinuumState>(bed)->get().positions.size();
    ASSERT_GT(heap_points, 0u);
    ASSERT_GT(bed_points, heap_points);
    for (int i = 0; i < 80; ++i) {
        step(sand_step);
    }
    const ContinuumState &rested = world_.get<ContinuumState>(heap)->get();
    ASSERT_EQ(rested.positions.size(), heap_points) << "each continuum keeps its own points";
    ASSERT_EQ(world_.get<ContinuumState>(bed)->get().positions.size(), bed_points);
    for (const Eigen::Vector3d &point : rested.positions) {
        ASSERT_TRUE(point.allFinite());
    }
    // The heap's lowest points start 2.5 cm above the bed's top points and land on them.
    EXPECT_LT(lowest(rested), bed_top + 0.01) << "the heap falls onto the bed";
    EXPECT_GT(lowest(rested), bed_top - 0.03) << "the bed holds the heap up";
}

TEST_P(PhysicsSystemTest, AClothDroppedOnASandBedComesToRestOnIt) {
    collide(place(Eigen::Vector3d::Zero()),
            geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()));
    const Entity bed = place(Eigen::Vector3d(0.0, 0.0, bed_top / 2.0));
    ASSERT_TRUE(world_.emplace(bed, sandBed()));
    const Entity sheet = deformable("hammock", "sheet", {}, Eigen::Vector3d(0.0, 0.0, bed_top + 0.02));
    for (int i = 0; i < 100; ++i) {
        ASSERT_NO_FATAL_FAILURE(step(sand_step));
    }
    const DeformableState &cloth = world_.get<DeformableState>(sheet)->get();
    const ContinuumState &sand = world_.get<ContinuumState>(bed)->get();
    EXPECT_TRUE(cloth.colliders.empty() && sand.colliders.empty()) << "a cloth meets sand as no collider";
    const auto middle = [](const Eigen::Vector3d &point) { return point.head<2>().cwiseAbs().maxCoeff() < 0.2; };
    f64 top = -std::numeric_limits<f64>::infinity();
    for (const Eigen::Vector3d &point : sand.positions) {
        ASSERT_TRUE(point.allFinite());
        if (middle(point)) {
            top = std::max(top, point.z());
        }
    }
    // Without the coupling the cloth falls through the bed onto the plane, 12 cm down. The bed's points lie 1.5 cm
    // apart.
    usize checked = 0;
    for (usize i = 0; i < cloth.positions.size(); ++i) {
        const Eigen::Vector3d &point = cloth.positions[i];
        ASSERT_TRUE(point.allFinite());
        if (!middle(point)) {
            continue;
        }
        EXPECT_GT(point.z(), top - 0.0075) << "the sand holds the cloth up";
        EXPECT_LT(point.z(), top + 0.015) << "the cloth lies on the sand";
        EXPECT_LT(cloth.velocities[i].norm(), 0.05) << "the cloth rests";
        ++checked;
    }
    EXPECT_GT(checked, 100U);
}

TEST_P(PhysicsSystemTest, ABedFollowsItsBodyCellByCellAndStaysAtRest) {
    collide(place(Eigen::Vector3d::Zero()),
            geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()));
    // 12 x 8 x 4 cells of the default grid's 1.5 cm pitch, its bottom points on the plane, where it starts at rest.
    const f64 pitch = 0.015;
    const Eigen::Vector3d size(0.18, 0.12, 0.06);
    const Entity body = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.5));
    const Entity bed = place(Eigen::Vector3d(0.0, 0.0, (size.z() - pitch) / 2.0));
    ASSERT_TRUE(
        world_.emplace(bed, Continuum{geometry::Box3f(size.cast<f32>()), asset::AssetId("physics/materials/sand"),
                                      Eigen::Vector3d::Zero(), true, body}));
    const auto hold = [&](f64 x) {
        ASSERT_TRUE(
            world_.set(body, ParentFromLocal{{}, Rigid::from(Rotation{}, Eigen::Vector3d(x, 0.0, 0.5)).unwrap()}));
        ASSERT_TRUE(world_.set(body, RigidMotion{}));
    };
    const auto bounds = [&]() {
        const ContinuumState &state = world_.get<ContinuumState>(bed)->get();
        Eigen::Vector3d low = Eigen::Vector3d::Constant(std::numeric_limits<f64>::infinity());
        Eigen::Vector3d high = -low;
        f64 speed = 0.0;
        for (usize p = 0; p < state.positions.size(); ++p) {
            low = low.cwiseMin(state.positions[p]);
            high = high.cwiseMax(state.positions[p]);
            speed = std::max(speed, state.velocities[p].norm());
        }
        return std::tuple{low, high, speed, state.positions.size()};
    };
    hold(0.0);
    step(sand_step);
    const auto [low, high, speed, points] = bounds();
    ASSERT_EQ(points, 12u * 8u * 4u);
    EXPECT_NEAR(low.z(), 0.0, 1e-3) << "its bottom points stand on the plane";
    // The body 10 cm along x: the window shifts a cell per interval until its center is within a cell, 6 cells on.
    for (int i = 0; i < 10; ++i) {
        hold(0.1);
        step(sand_step);
        const auto [moved_low, moved_high, moved_speed, moved_points] = bounds();
        ASSERT_EQ(moved_points, points) << "the cells it enters fill as many rows as those it leaves free";
        EXPECT_LT(moved_speed, 0.02) << "the sand stays at rest as the window shifts, interval " << i;
    }
    const auto [shifted_low, shifted_high, shifted_speed, shifted_points] = bounds();
    EXPECT_NEAR(shifted_low.x(), low.x() + (6.0 * pitch), 1e-3);
    EXPECT_NEAR(shifted_high.x(), high.x() + (6.0 * pitch), 1e-3);
    EXPECT_NEAR(shifted_low.y(), low.y(), 1e-3) << "walls hold its sides";
    EXPECT_NEAR(shifted_high.y(), high.y(), 1e-3);
    EXPECT_NEAR(shifted_high.z(), high.z(), 1e-3) << "its edges do not slump";
    // Following none, it stays where it is.
    ASSERT_TRUE(world_.set(bed, Continuum{geometry::Box3f(size.cast<f32>()), asset::AssetId("physics/materials/sand"),
                                          Eigen::Vector3d::Zero(), true, Entity{}}));
    for (int i = 0; i < 3; ++i) {
        hold(-0.2);
        step(sand_step);
    }
    EXPECT_NEAR(std::get<0>(bounds()).x(), shifted_low.x(), 1e-3) << "a change of what it follows does not respawn it";
}

TEST_P(PhysicsSystemTest, AFootPloughingThroughABedThatFollowsItMeetsSandAllTheWay) {
    collide(place(Eigen::Vector3d::Zero()),
            geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()));
    // The bed of the cell-by-cell test; a 4 cm foot on a slider along x, its bottom 1.5 cm into the sand's top points.
    const f64 pitch = 0.015;
    const Eigen::Vector3d size(0.18, 0.12, 0.06);
    const f64 half = 0.02;
    const f64 top = size.z() - pitch;
    const Entity root = place(Eigen::Vector3d::Zero());
    const Entity slider = joint(root, "slider", kinematics::PrismaticJointParam(Eigen::Vector3f::UnitX()), {},
                                Eigen::Vector3d(0.0, 0.0, top + half - pitch));
    const Entity foot = link(slider, "foot", BodyInertia{1.0, boxInertia(1.0, Eigen::Vector3d::Constant(half))});
    const Entity sole = place(Eigen::Vector3d::Zero(), foot);
    collide(sole, geometry::Box3f(Eigen::Vector3f::Constant(static_cast<f32>(2.0 * half))));
    ASSERT_TRUE(articulate(world_, root, {foot}));
    const Entity bed = place(Eigen::Vector3d(0.0, 0.0, (size.z() - pitch) / 2.0));
    ASSERT_TRUE(
        world_.emplace(bed, Continuum{geometry::Box3f(size.cast<f32>()), asset::AssetId("physics/materials/sand"),
                                      Eigen::Vector3d::Zero(), true, foot}));
    // Set moving at 0.2 m/s each step for 0.75 s, the sand's drag slowing it within each, it ends about 13 cm on, its
    // sole 2 cm past where the bed's sand spawned.
    const f64 speed = 0.2;
    std::vector<f64> drags;
    for (int i = 0; i < 150; ++i) {
        world_.write<Articulation>(root)->get().v(0) = speed;
        step(sand_step);
        const ContinuumState &state = world_.get<ContinuumState>(bed)->get();
        for (const Eigen::Vector3d &point : state.positions) {
            ASSERT_TRUE(point.allFinite());
        }
        if (i >= 50) {
            ASSERT_EQ(state.colliders, std::vector<Entity>{sole}) << "the foot is in the sand, interval " << i;
            drags.push_back(state.reactions[0][3] / sand_step);
        }
    }
    const f64 reached = articulation(root).q(0);
    EXPECT_GT(reached, size.x() / 2.0 + half + pitch);
    const ContinuumState &state = world_.get<ContinuumState>(bed)->get();
    f64 low = std::numeric_limits<f64>::infinity();
    f64 high = -low;
    for (const Eigen::Vector3d &point : state.positions) {
        low = std::min(low, point.x());
        high = std::max(high, point.x());
    }
    EXPECT_NEAR((low + high) / 2.0, reached, 2.0 * pitch) << "the window is centered on the foot";
    const f64 drag = std::accumulate(drags.begin(), drags.end(), 0.0) / static_cast<f64>(drags.size());
    EXPECT_LT(drag, 0.0) << "the sand drags against the foot's motion";
}

/// The farthest a point of `a` is from its point of `b`, infinite when they differ in count.
f64 farthest(const std::vector<Eigen::Vector3d> &a, const std::vector<Eigen::Vector3d> &b) {
    if (a.size() != b.size()) {
        return std::numeric_limits<f64>::infinity();
    }
    f64 far = 0.0;
    for (usize i = 0; i < a.size(); ++i) {
        far = std::max(far, (a[i] - b[i]).norm());
    }
    return far;
}

TEST_P(PhysicsSystemTest, HeldWorldsTakeTheComponentsForcesForOneStepAsTheSystemDoes) {
    const auto build = [&] {
        const Entity body = rigidBody(Eigen::Vector3d::Zero());
        scene_->write<RigidMotion>(body)->get().force = Eigen::Vector3d(4.0, 0.0, 0.0);
        const Entity root = place(Eigen::Vector3d(1.0, 0.0, 0.0));
        const Entity slide = joint(root, "slide", kinematics::PrismaticJointParam(Eigen::Vector3f::UnitX()));
        const Entity link = this->link(slide, "link", BodyInertia{1.0, Eigen::Matrix3d::Identity() * 1e-4});
        EXPECT_TRUE(articulate(*scene_, root, {link}));
        scene_->write<Articulation>(root)->get().tau = Eigen::VectorXd::Constant(1, 2.0);
        return std::vector<Entity>{body, root};
    };
    const f64 dt = 0.01;
    const Alone alone = stepHeldAndAlone(build, dt, 4);
    ASSERT_EQ(alone.made.size(), 2U);
    const auto [body, root] = std::pair{alone.made[0], alone.made[1]};
    EXPECT_NEAR(motion(body).linear_velocity.x(), 4.0 * dt, solved()) << "the body's force acts for one step";
    EXPECT_NEAR(motion(body).linear_velocity.x(), alone.world->get<RigidMotion>(body)->get().linear_velocity.x(),
                solved());
    EXPECT_NEAR(articulation(root).v(0), 2.0 * dt, solved()) << "the joint's force acts for one step";
    EXPECT_NEAR(articulation(root).v(0), alone.world->get<Articulation>(root)->get().v(0), solved());
}

TEST_P(PhysicsSystemTest, AHeldBoxSinksIntoASandBedAsTheSystemStepsIt) {
    const Eigen::Vector3d half = Eigen::Vector3d::Constant(0.06);
    const auto build = [&] {
        const Entity box = place(Eigen::Vector3d(0.0, 0.0, bed_top + half.z() + 0.005));
        EXPECT_TRUE(scene_->emplace(box, BodyInertia{1.0, boxInertia(1.0, half)}));
        EXPECT_TRUE(scene_->emplace(box, RigidMotion{}));
        collide(box, geometry::Box3f((2.0 * half).cast<f32>()));
        collide(place(Eigen::Vector3d::Zero()),
                geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()));
        const Entity bed = place(Eigen::Vector3d(0.0, 0.0, bed_top / 2.0));
        EXPECT_TRUE(scene_->emplace(bed, sandBed()));
        return std::vector<Entity>{box, bed};
    };
    const Alone alone = stepHeldAndAlone(build, sand_step, 40);
    ASSERT_EQ(alone.made.size(), 2U);
    const auto [box, bed] = std::pair{alone.made[0], alone.made[1]};
    ASSERT_TRUE(world_.get<ContinuumState>(bed) && alone.world->get<ContinuumState>(bed));
    const Rigid &alone_box = transformAs<Rigid>(alone.world->get<ParentFromLocal>(box)->get().transform).unwrap().get();
    const f64 close = std::max(1e-9, 10.0 * solved());
    EXPECT_LT((pose(box).translation() - alone_box.translation()).norm(), close)
        << pose(box).translation().transpose() << " against " << alone_box.translation().transpose();
    EXPECT_LT(pose(box).translation().z(), bed_top + half.z() - 0.005) << "the box sank into the sand";
    const ContinuumState &state = world_.get<ContinuumState>(bed)->get();
    const ContinuumState &alone_state = alone.world->get<ContinuumState>(bed)->get();
    EXPECT_LT(farthest(state.positions, alone_state.positions), close);
    EXPECT_EQ(state.colliders, alone_state.colliders);
}

TEST_P(PhysicsSystemTest, HeldWorldsOfWhichOneHoldsASandBedStepAsTheSystemStepsThem) {
    // A box over the shared plane in each of three worlds, the middle one's on a sand bed of its own.
    const Eigen::Vector3d half = Eigen::Vector3d::Constant(0.06);
    const auto build = [&] {
        collide(place(Eigen::Vector3d::Zero()),
                geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()));
        std::vector<Entity> made;
        for (u32 w = 0; w < 3; ++w) {
            const Entity box = place(Eigen::Vector3d(0.0, 0.0, bed_top + half.z() + 0.005));
            EXPECT_TRUE(scene_->emplace(box, BodyInertia{1.0, boxInertia(1.0, half)}));
            EXPECT_TRUE(scene_->emplace(box, RigidMotion{}));
            EXPECT_TRUE(scene_->emplace(box, PhysicsWorld{w}));
            collide(box, geometry::Box3f((2.0 * half).cast<f32>()));
            made.push_back(box);
        }
        const Entity bed = place(Eigen::Vector3d(0.0, 0.0, bed_top / 2.0));
        EXPECT_TRUE(scene_->emplace(bed, sandBed()));
        EXPECT_TRUE(scene_->emplace(bed, PhysicsWorld{1}));
        made.push_back(bed);
        return made;
    };
    const Alone alone = stepHeldAndAlone(build, sand_step, 60);
    ASSERT_EQ(alone.made.size(), 4U);
    const Entity bed = alone.made[3];
    ASSERT_TRUE(world_.get<ContinuumState>(bed) && alone.world->get<ContinuumState>(bed));
    const f64 close = std::max(1e-9, 10.0 * solved());
    for (u32 w = 0; w < 3; ++w) {
        const Entity box = alone.made[w];
        const Rigid &alone_box =
            transformAs<Rigid>(alone.world->get<ParentFromLocal>(box)->get().transform).unwrap().get();
        EXPECT_LT((pose(box).translation() - alone_box.translation()).norm(), close)
            << "world " << w << ": " << pose(box).translation().transpose() << " against "
            << alone_box.translation().transpose();
        if (w == 1) {
            EXPECT_GT(pose(box).translation().z(), bed_top + half.z() - 0.04) << "the sand holds the box up";
        } else {
            EXPECT_NEAR(pose(box).translation().z(), half.z(), 0.01) << "world " << w << "'s box rests on the plane";
        }
    }
    const ContinuumState &state = world_.get<ContinuumState>(bed)->get();
    const ContinuumState &alone_state = alone.world->get<ContinuumState>(bed)->get();
    EXPECT_LT(farthest(state.positions, alone_state.positions), close);
    EXPECT_EQ(state.colliders, std::vector<Entity>{alone.made[1]}) << "only its own world's box meets the sand";
    EXPECT_EQ(state.colliders, alone_state.colliders);
}

TEST_P(PhysicsSystemTest, AHeldFootPloughsThroughABedThatFollowsItAsTheSystemStepsIt) {
    // The ploughing test's foot and following bed, its slider's servo driving it at the speed that test sets.
    const f64 pitch = 0.015;
    const Eigen::Vector3d size(0.18, 0.12, 0.06);
    const f64 half = 0.02;
    const f64 top = size.z() - pitch;
    const auto build = [&] {
        collide(place(Eigen::Vector3d::Zero()),
                geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()));
        const Entity root = place(Eigen::Vector3d::Zero());
        const Entity slider = joint(root, "slider", kinematics::PrismaticJointParam(Eigen::Vector3f::UnitX()), {},
                                    Eigen::Vector3d(0.0, 0.0, top + half - pitch));
        Actuator servo;
        servo.motor.control = MotorControl::Velocity;
        servo.motor.kv = 200.0;
        servo.gear = 1.0;
        servo.control = 0.2;
        EXPECT_TRUE(scene_->emplace(slider, servo));
        const Entity foot = link(slider, "foot", BodyInertia{1.0, boxInertia(1.0, Eigen::Vector3d::Constant(half))});
        const Entity sole = place(Eigen::Vector3d::Zero(), foot);
        collide(sole, geometry::Box3f(Eigen::Vector3f::Constant(static_cast<f32>(2.0 * half))));
        EXPECT_TRUE(articulate(*scene_, root, {foot}));
        const Entity bed = place(Eigen::Vector3d(0.0, 0.0, (size.z() - pitch) / 2.0));
        EXPECT_TRUE(
            scene_->emplace(bed, Continuum{geometry::Box3f(size.cast<f32>()), asset::AssetId("physics/materials/sand"),
                                           Eigen::Vector3d::Zero(), true, foot}));
        return std::vector<Entity>{root, sole, bed};
    };
    const Alone alone = stepHeldAndAlone(build, sand_step, 100);
    ASSERT_EQ(alone.made.size(), 3U);
    const Entity root = alone.made[0];
    const Entity bed = alone.made[2];
    ASSERT_TRUE(world_.get<ContinuumState>(bed) && alone.world->get<ContinuumState>(bed));
    const Articulation &alone_tree = alone.world->get<Articulation>(root)->get();
    const f64 close = std::max(1e-9, 10.0 * solved());
    EXPECT_LT((articulation(root).q - alone_tree.q).norm(), close)
        << articulation(root).q.transpose() << " against " << alone_tree.q.transpose();
    EXPECT_LT((articulation(root).v - alone_tree.v).norm(), close);
    EXPECT_GT(articulation(root).q(0), 2.0 * pitch) << "the bed followed the foot more than a cell";
    const ContinuumState &state = world_.get<ContinuumState>(bed)->get();
    const ContinuumState &alone_state = alone.world->get<ContinuumState>(bed)->get();
    EXPECT_LT(farthest(state.positions, alone_state.positions), close);
    EXPECT_EQ(state.colliders, (std::vector<Entity>{alone.made[1]}));
    EXPECT_EQ(state.colliders, alone_state.colliders);
}

TEST_P(PhysicsSystemTest, AHeldBoxFallsOntoAHammockAsTheSystemStepsIt) {
    const Eigen::Vector3d half = Eigen::Vector3d::Constant(0.05);
    const auto build = [&] {
        const Entity box = place(Eigen::Vector3d(0.0, 0.0, 0.1));
        EXPECT_TRUE(scene_->emplace(box, BodyInertia{0.2, boxInertia(0.2, half)}));
        EXPECT_TRUE(scene_->emplace(box, RigidMotion{}));
        collide(box, geometry::Box3f((2.0 * half).cast<f32>()));
        return std::vector<Entity>{box, hammock()};
    };
    const Alone alone = stepHeldAndAlone(build, 1.0 / 60.0, 40);
    ASSERT_EQ(alone.made.size(), 2U);
    const auto [box, sheet] = std::pair{alone.made[0], alone.made[1]};
    ASSERT_TRUE(world_.get<DeformableState>(sheet) && alone.world->get<DeformableState>(sheet));
    const Rigid &alone_box = transformAs<Rigid>(alone.world->get<ParentFromLocal>(box)->get().transform).unwrap().get();
    const f64 close = std::max(1e-9, 10.0 * solved());
    EXPECT_LT((pose(box).translation() - alone_box.translation()).norm(), close)
        << pose(box).translation().transpose() << " against " << alone_box.translation().transpose();
    EXPECT_LT(pose(box).translation().z(), 0.05) << "the box fell onto the sheet";
    const DeformableState &state = world_.get<DeformableState>(sheet)->get();
    const DeformableState &alone_state = alone.world->get<DeformableState>(sheet)->get();
    EXPECT_LT(farthest(state.positions, alone_state.positions), close);
    EXPECT_EQ(state.colliders, std::vector<Entity>{box});
    EXPECT_EQ(state.colliders, alone_state.colliders);
}

TEST_P(PhysicsSystemTest, AHeldClothFallsOntoASandBedAsTheSystemStepsIt) {
    const auto build = [&] {
        collide(place(Eigen::Vector3d::Zero()),
                geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()));
        const Entity bed = place(Eigen::Vector3d(0.0, 0.0, bed_top / 2.0));
        EXPECT_TRUE(scene_->emplace(bed, sandBed()));
        // Held worlds hold a body.
        const Eigen::Vector3d half = Eigen::Vector3d::Constant(0.05);
        const Entity box = place(Eigen::Vector3d(0.8, 0.0, half.z()));
        EXPECT_TRUE(scene_->emplace(box, BodyInertia{0.2, boxInertia(0.2, half)}));
        EXPECT_TRUE(scene_->emplace(box, RigidMotion{}));
        collide(box, geometry::Box3f((2.0 * half).cast<f32>()));
        return std::vector<Entity>{deformable("hammock", "sheet", {}, Eigen::Vector3d(0.0, 0.0, bed_top + 0.02)), bed};
    };
    const Alone alone = stepHeldAndAlone(build, sand_step, 40);
    ASSERT_EQ(alone.made.size(), 2U);
    const auto [sheet, bed] = std::pair{alone.made[0], alone.made[1]};
    ASSERT_TRUE(world_.get<DeformableState>(sheet) && alone.world->get<DeformableState>(sheet));
    ASSERT_TRUE(world_.get<ContinuumState>(bed) && alone.world->get<ContinuumState>(bed));
    const f64 close = std::max(1e-9, 10.0 * solved());
    const DeformableState &cloth = world_.get<DeformableState>(sheet)->get();
    EXPECT_LT(farthest(cloth.positions, alone.world->get<DeformableState>(sheet)->get().positions), close);
    EXPECT_LT(farthest(world_.get<ContinuumState>(bed)->get().positions,
                       alone.world->get<ContinuumState>(bed)->get().positions),
              close);
    f64 lowest = std::numeric_limits<f64>::infinity();
    for (const Eigen::Vector3d &point : cloth.positions) {
        if (point.head<2>().cwiseAbs().maxCoeff() < 0.2) {
            lowest = std::min(lowest, point.z());
        }
    }
    EXPECT_GT(lowest, bed_top - 0.03) << "the sand holds the cloth's middle up";
}

INSTANTIATE_TEST_SUITE_P(Devices, PhysicsSystemTest, ::testing::ValuesIn(testDevices()),
                         [](const ::testing::TestParamInfo<TestDevice> &info) { return info.param.name; });
INSTANTIATE_TEST_SUITE_P(Devices, RestingBoxTest, ::testing::ValuesIn(testDevices()),
                         [](const ::testing::TestParamInfo<TestDevice> &info) { return info.param.name; });
INSTANTIATE_TEST_SUITE_P(Devices, ArticulationJointTest, ::testing::ValuesIn(testDevices()),
                         [](const ::testing::TestParamInfo<TestDevice> &info) { return info.param.name; });
INSTANTIATE_TEST_SUITE_P(Devices, ParallelogramTest, ::testing::ValuesIn(testDevices()),
                         [](const ::testing::TestParamInfo<TestDevice> &info) { return info.param.name; });

TEST(StaticTreeTest, HoldsEveryLeafOnceUnderBoxesHoldingTheirChildren) {
    WorldRows rows;
    std::vector<f64> boxes;
    std::vector<i32> leaves;
    for (int i = 0; i < 37; ++i) {
        const f64 x = std::sin(i * 1.7) * 10.0;
        const f64 y = std::cos(i * 0.9) * 5.0;
        boxes.insert(boxes.end(), {x - 0.5, y - 0.25, -0.1, x + 0.5, y + 0.25, 0.1});
        leaves.push_back(i < 30 ? i : -2 - (i - 30));
    }
    rows.tree_bounds.clear();
    rows.tree_links.clear();
    const std::array<i32, 2> root = buildStaticTree(boxes, leaves, rows.tree_bounds, rows.tree_links);
    EXPECT_EQ(root, (std::array<i32, 2>{0, 2 * 37 - 1}));
    rows.tree_roots = {root[0], root[1]};
    for (int i = 0; i < 30; ++i) {
        rows.shapes.push_back(Entity{static_cast<u32>(i), 1});
        rows.shape_world.push_back(WorldRows::every_world);
        rows.shape_body.push_back(-1);
        rows.kind.push_back(0);
        rows.material.push_back(0);
        rows.geometry.insert(rows.geometry.end(), {0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0});
        rows.hull.push_back(-1);
        rows.sdf.push_back(-1);
    }
    rows.shapes.push_back(Entity{30, 1});
    rows.shape_world.push_back(WorldRows::every_world);
    rows.shape_body.push_back(-1);
    rows.kind.push_back(5);
    rows.material.push_back(0);
    rows.geometry.insert(rows.geometry.end(), {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0});
    rows.hull.push_back(-1);
    rows.sdf.push_back(-1);
    rows.static_shapes = 31;
    for (u32 row = 0; row < rows.static_shapes; ++row) {
        rows.filter.insert(rows.filter.end(), {1, -1, -1});
        rows.report.push_back(0);
    }
    rows.materials.assign(WorldRows::material_width, 0.0);
    for (int t = 0; t < 7; ++t) {
        rows.triangles.insert(rows.triangles.end(), 10, 0.0);
        rows.triangle_edges.push_back(7);
        rows.triangle_owners.push_back(30);
        rows.triangle_numbers.push_back(static_cast<u32>(t));
    }
    const auto valid = rows.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();

    // World 1's own leaf 0 does not belong in world 0, which shares the tree of every world's leaves.
    rows.shape_world[0] = 1;
    rows.tree_roots = {root[0], root[1], root[0], root[1]};
    EXPECT_FALSE(rows.validate()) << "world 0's tree holds world 1's leaf";
    std::vector<f64> shared_boxes(boxes.begin() + 6, boxes.end());
    std::vector<i32> shared_leaves(leaves.begin() + 1, leaves.end());
    rows.tree_bounds.clear();
    rows.tree_links.clear();
    const std::array<i32, 2> shared = buildStaticTree(shared_boxes, shared_leaves, rows.tree_bounds, rows.tree_links);
    const std::array<i32, 2> own = buildStaticTree(boxes, leaves, rows.tree_bounds, rows.tree_links);
    EXPECT_EQ(own, (std::array<i32, 2>{2 * 36 - 1, (2 * 36 - 1) + (2 * 37 - 1)})) << "a tree follows the one before";
    rows.tree_roots = {shared[0], shared[1], own[0], own[1]};
    const auto worlds = rows.validate();
    EXPECT_TRUE(worlds) << worlds.unwrap_err();

    rows.tree_bounds[0] += 1.0;
    EXPECT_FALSE(rows.validate()) << "the root no longer holds its children";
}

} // namespace
} // namespace physics
} // namespace vernon

#endif

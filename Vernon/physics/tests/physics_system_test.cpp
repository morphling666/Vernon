#include "asset/asset_service.h"
#include "backends/runtime.h"
#include "geometry/algorithm/quick_hull.h"
#include "geometry/surface_mesh/shapes.h"
#include "physics/physics_system.h"
#include "program/core/program_provider.h"
#include "world/name.h"
#include "world/transform_hierarchy.h"

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <limits>
#include <numeric>

#if defined(VERNON_PHYSICS_COOKED_ASSETS)

namespace vernon {
namespace physics {
namespace {

using world::Entity;
using Rotation = utils::Rotation<f64, 3>;
using Rigid = utils::RigidTransform<f64, 3>;

/// Where a test steps: the CPU's f64 tiers or a GPU backend's f32 ones. `exact` bounds what both engines compute to
/// rounding, which f32 widens.
struct TestDevice {
    std::string name;
    PhysicsDevice device;
    backend::DeviceBackend backend;
    std::string root;
    f64 exact;
};

void PrintTo(const TestDevice &device, std::ostream *out) { *out << device.name; }

std::vector<TestDevice> testDevices() {
    std::vector<TestDevice> devices{{"Cpu", PhysicsDevice::Cpu, backend::DeviceBackend::Cpu, "builtin", 1e-12}};
#if defined(VERNON_HAS_VULKAN_RUNTIME)
    devices.push_back({"Vulkan", PhysicsDevice::Gpu, backend::DeviceBackend::Vulkan, "vulkan/builtin", 2e-5});
#endif
#if defined(VERNON_HAS_DIRECTX12_RUNTIME)
    devices.push_back({"DirectX", PhysicsDevice::Gpu, backend::DeviceBackend::DirectX, "directx/builtin", 2e-5});
#endif
    return devices;
}

class PhysicsSystemTest : public ::testing::TestWithParam<TestDevice> {
protected:
    PhysicsSystemTest() { world_.addDerivation<TransformHierarchy>(); }

    void SetUp() override {
        const TestDevice &device = GetParam();
        if (device.device == PhysicsDevice::Gpu) {
            auto initialized = backend::Runtime::initialize(device.backend);
            ASSERT_TRUE(initialized) << initialized.unwrap_err();
        }
        asset::AssetServiceConfig config;
        config.addProvider<program::ProgramProvider>([]() -> Result<program::SharedProgramRuntime, std::string> {
            return Ok(backend::Runtime::programRuntimeState());
        });
        ASSERT_TRUE(asset::AssetService::init(std::move(config)));
        auto provider = asset::AssetService::provider<program::ProgramProvider>();
        ASSERT_TRUE(provider) << provider.unwrap_err();
        const std::filesystem::path cooked(VERNON_PHYSICS_COOKED_ASSETS);
        ASSERT_TRUE(provider.unwrap().get().mount(cooked / device.root));
        PhysicsOptions options;
        options.device = device.device;
        options.world_files = cooked / "builtin" / "physics" / "world";
        options.deformable_files = cooked / "builtin" / "physics" / "deformables";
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
        const Entity entity = world_.create();
        EXPECT_TRUE(world_.emplace(entity, ParentFromLocal{parent, Rigid::from(Rotation{}, position).unwrap()}));
        return entity;
    }

    Entity rigidBody(const Eigen::Vector3d &position, f64 mass = 1.0) {
        const Entity body = place(position);
        EXPECT_TRUE(world_.emplace(body, BodyInertia{mass, Eigen::Matrix3d::Identity() * mass * 0.1}));
        EXPECT_TRUE(world_.emplace(body, RigidMotion{}));
        return body;
    }

    Entity particle(const Eigen::Vector3d &position, f64 mass = 1.0) {
        const Entity body = place(position);
        EXPECT_TRUE(world_.emplace(body, BodyInertia{mass}));
        EXPECT_TRUE(world_.emplace(body, PointMotion{}));
        return body;
    }

    void collide(Entity entity, ColliderShape shape, ContactMaterial material = {}) {
        EXPECT_TRUE(world_.emplace(entity, Collider{std::move(shape), material}));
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
        EXPECT_TRUE(world_.emplace(entity, world::Name{name}));
        EXPECT_TRUE(world_.emplace(entity, Joint{std::move(param), dynamics}));
        return entity;
    }

    Entity link(Entity parent, const std::string &name, BodyInertia inertia,
                const Eigen::Vector3d &position = Eigen::Vector3d::Zero()) {
        const Entity entity = place(position, parent);
        EXPECT_TRUE(world_.emplace(entity, world::Name{name}));
        EXPECT_TRUE(world_.emplace(entity, std::move(inertia)));
        return entity;
    }

    const Articulation &articulation(Entity root) const { return world_.get<Articulation>(root)->get(); }

    /// What has a closed form, the rows' step matches to its solver's tolerance.
    f64 solved() const { return GetParam().device == PhysicsDevice::Cpu ? 1e-9 : 1e-4; }

    world::World world_{world::WorldOptions{1}};
    std::unique_ptr<world::Schedule> schedule_ = std::make_unique<world::Schedule>();
    PhysicsSystem *system_{nullptr};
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
    EXPECT_GE(world_.get<Rest>(box)->get().still_for, rest_time);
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
    EXPECT_LT(motion(ball).linear_velocity.norm(), still_speed);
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
    EXPECT_LT(motion(braked).angular_velocity.norm(), still_spin);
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
    // The motor at 0 pushes 100 toward 1; the joint feels twice that.
    EXPECT_NEAR(world_.get<Actuator>(joint_)->get().force, 100.0, 100.0 * solved());
    EXPECT_NEAR(v(), time_step * 200.0, solved());

    push(300);
    EXPECT_NEAR(q(), 0.5, 1e-3);
    EXPECT_NEAR(world_.get<Actuator>(joint_)->get().force, 0.0, 0.1);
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

/// The signed distance from `point` to a box of `half` extents at `pose`.
f64 boxDistance(const Eigen::Vector3d &point, const Rigid &pose, const Eigen::Vector3d &half) {
    const Eigen::Vector3d q = (pose.linear().transpose() * (point - pose.translation())).cwiseAbs() - half;
    return q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
}

Eigen::Matrix3d boxInertia(f64 mass, const Eigen::Vector3d &half) {
    const Eigen::Vector3d s = half.cwiseProduct(half);
    return (mass / 3.0 * Eigen::Vector3d(s.y() + s.z(), s.x() + s.z(), s.x() + s.y())).asDiagonal();
}

/// The cooked hammock and curtain are coupling.py's tests' scenes (test_coupling.py), so the System's coupling holds
/// to what those check; f32 widens the momentum balances.
TEST_P(PhysicsSystemTest, ABoxDroppedOnAHammockComesToRestOnIt) {
    const Eigen::Vector3d half = Eigen::Vector3d::Constant(0.05);
    const f64 mass = 0.2;
    const Entity box = place(Eigen::Vector3d(0.0, 0.0, 0.1));
    ASSERT_TRUE(world_.emplace(box, BodyInertia{mass, boxInertia(mass, half)}));
    ASSERT_TRUE(world_.emplace(box, RigidMotion{}));
    collide(box, geometry::Box3f((2.0 * half).cast<f32>()));
    const Entity hammock = place(Eigen::Vector3d::Zero());
    ASSERT_TRUE(world_.emplace(hammock, Deformable{"hammock"}));
    const f64 dt = 1.0 / 60.0;
    f64 nearest = std::numeric_limits<f64>::infinity();
    std::vector<f64> heights;
    std::vector<f64> pushes;
    for (int i = 0; i < 200; ++i) {
        step(dt);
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
    const f64 balance = GetParam().device == PhysicsDevice::Cpu ? 0.02 : 0.05;
    EXPECT_NEAR(push, mass * gravity_acc, balance * mass * gravity_acc) << "the cloth bears the box's weight";
    const DeformableRender &render = *world_.get<DeformableState>(hammock)->get().render;
    EXPECT_EQ(render.triangles.size(), 2U * 3U * 2U * 16U * 16U) << "a cloth draws both sides";
    EXPECT_EQ(render.embedding.particles, 17U * 17U);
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
    const Entity curtain = place(Eigen::Vector3d::Zero());
    ASSERT_TRUE(world_.emplace(curtain, Deformable{"curtain"}));
    const f64 dt = 1.0 / 60.0;
    f64 nearest = std::numeric_limits<f64>::infinity();
    std::vector<f64> speeds;
    std::vector<f64> swings;
    bool met = false;
    for (int i = 0; i < 40; ++i) {
        step(dt);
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
    // A link takes its reactions over the next step, so the last step's are not yet in its speed.
    const f64 moment = boxInertia(mass, half)(2, 2) + mass * 0.3 * 0.3;
    const f64 taken = std::accumulate(swings.begin(), swings.end() - 1, 0.0);
    const f64 balance = GetParam().device == PhysicsDevice::Cpu ? 0.03 : 0.05;
    EXPECT_NEAR(moment * (speeds.back() - 2.0), taken, balance * std::abs(taken));
}

TEST_P(PhysicsSystemTest, ADeformableMeetsTheCollidersNearItAndRestsOnThePlaneBelowIt) {
    const Entity ball = rigidBody(Eigen::Vector3d(0.1, 0.0, 0.08), 0.2);
    collide(ball, geometry::Sphere3f(0.05f));
    const Entity far = rigidBody(Eigen::Vector3d(5.0, 0.0, 0.08), 0.2);
    collide(far, geometry::Sphere3f(0.05f));
    const f64 floor = -0.03;
    collide(place(Eigen::Vector3d(0.0, 0.0, floor)),
            geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()));
    const Entity hammock = place(Eigen::Vector3d::Zero());
    ASSERT_TRUE(world_.emplace(hammock, Deformable{"hammock"}));
    f64 lowest = std::numeric_limits<f64>::infinity();
    f64 nearest = std::numeric_limits<f64>::infinity();
    for (int i = 0; i < 120; ++i) {
        step(1.0 / 60.0);
        const DeformableState &state = world_.get<DeformableState>(hammock)->get();
        ASSERT_EQ(state.colliders, std::vector<Entity>{ball}) << "the far ball and the plane are no colliders";
        for (const Eigen::Vector3d &point : state.positions) {
            lowest = std::min(lowest, point.z());
            nearest = std::min(nearest, (point - pose(ball).translation()).norm() - 0.05);
        }
    }
    EXPECT_GT(lowest, floor - 1e-3) << "the cloth rests on the plane, its ground";
    EXPECT_GT(nearest, -1e-3) << "no particle enters the ball";

    ASSERT_TRUE(world_.set(hammock, Deformable{"missing"}));
    const auto failed = tryStep(1.0 / 60.0);
    ASSERT_TRUE(failed.is_err());
    EXPECT_NE(failed.unwrap_err().find("missing_f"), std::string::npos) << failed.unwrap_err();
}

INSTANTIATE_TEST_SUITE_P(Devices, PhysicsSystemTest, ::testing::ValuesIn(testDevices()),
                         [](const ::testing::TestParamInfo<TestDevice> &info) { return info.param.name; });
INSTANTIATE_TEST_SUITE_P(Devices, RestingBoxTest, ::testing::ValuesIn(testDevices()),
                         [](const ::testing::TestParamInfo<TestDevice> &info) { return info.param.name; });
INSTANTIATE_TEST_SUITE_P(Devices, ArticulationJointTest, ::testing::ValuesIn(testDevices()),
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
    buildStaticTree(boxes, leaves, rows.tree_bounds, rows.tree_links);
    rows.tree_root = {0, 2 * 37 - 1};
    for (int i = 0; i < 30; ++i) {
        rows.shapes.push_back(Entity{static_cast<u32>(i), 1});
        rows.shape_body.push_back(-1);
        rows.kind.push_back(0);
        rows.material.push_back(0);
        rows.geometry.insert(rows.geometry.end(), {0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0});
        rows.hull.push_back(-1);
        rows.sdf.push_back(-1);
    }
    rows.shapes.push_back(Entity{30, 1});
    rows.shape_body.push_back(-1);
    rows.kind.push_back(5);
    rows.material.push_back(0);
    rows.geometry.insert(rows.geometry.end(), {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0});
    rows.hull.push_back(-1);
    rows.sdf.push_back(-1);
    rows.static_shapes = 31;
    rows.materials.assign(10, 0.0);
    for (int t = 0; t < 7; ++t) {
        rows.triangles.insert(rows.triangles.end(), 10, 0.0);
        rows.triangle_edges.push_back(7);
        rows.triangle_owners.push_back(30);
    }
    const auto valid = rows.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();

    rows.tree_bounds[0] += 1.0;
    EXPECT_FALSE(rows.validate()) << "the root no longer holds its children";
}

} // namespace
} // namespace physics
} // namespace vernon

#endif

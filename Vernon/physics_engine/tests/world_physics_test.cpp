#include "physics_engine/articulation.h"
#include "physics_engine/collision_detector.h"
#include "physics_engine/physics_traits.h"
#include "physics_engine/simulation.h"
#include "scene/transform_hierarchy.h"
#include "world/name.h"

#include <Eigen/Geometry>
#include <gtest/gtest.h>

namespace vernon {
namespace physics {
namespace {

using world::Entity;
using Rotation = utils::Rotation<f64, 3>;
using Rigid = utils::RigidTransform<f64, 3>;

class WorldPhysicsTest : public ::testing::Test {
protected:
    WorldPhysicsTest() { world_.addDerivation<TransformHierarchy>(); }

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

    const Rigid &pose(Entity entity) const {
        return transformAs<Rigid>(world_.get<ParentFromLocal>(entity)->get().transform)
            .expect("a body keeps a rigid pose")
            .get();
    }

    const Rigid &worldPose(Entity entity) const {
        return transformAs<Rigid>(world_.get<WorldFromLocal>(entity)->get().transform)
            .expect("a body keeps a rigid pose")
            .get();
    }

    /// A link named `name` below `parent`, its center of mass `center` from its origin.
    Entity link(const std::string &name, Entity parent, const Eigen::Vector3d &center = Eigen::Vector3d::Zero()) {
        const Entity entity = place(Eigen::Vector3d::Zero(), parent);
        EXPECT_TRUE(world_.emplace(entity, world::Name{name}));
        EXPECT_TRUE(world_.emplace(entity, BodyInertia{1.0, Eigen::Matrix3d::Identity() * 1e-4, center}));
        return entity;
    }

    /// A hinge about y named `name`, resting at `position` in `parent`, its range `limit`.
    Entity hinge(const std::string &name, Entity parent, const Eigen::Vector3d &position = Eigen::Vector3d::Zero(),
                 kinematics::JointLimit limit = {}) {
        const Entity entity = place(position, parent);
        EXPECT_TRUE(world_.emplace(entity, world::Name{name}));
        EXPECT_TRUE(world_.emplace(entity, Joint{kinematics::RevoluteJointParam(Eigen::Vector3f::UnitY(), limit)}));
        return entity;
    }

    std::vector<ColliderContact> contacts(f64 margin = 0.0) {
        auto found = detectContacts(world_, margin);
        EXPECT_TRUE(found) << found.unwrap_err();
        return found ? std::move(found).unwrap() : std::vector<ColliderContact>{};
    }

    void step(f64 time_step) {
        const auto stepped = simulate(world_, contacts(contactMargin(time_step)), time_step);
        ASSERT_TRUE(stepped) << stepped.unwrap_err();
    }

    world::World world_{world::WorldOptions{1}};
};

TEST_F(WorldPhysicsTest, OverlappingBodiesTouchAlongTheNormalSeparatingThem) {
    const Entity left = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.0));
    const Entity right = rigidBody(Eigen::Vector3d(0.8, 0.0, 0.0));
    collide(left, geometry::Sphere3f(0.5f));
    collide(right, geometry::Sphere3f(0.5f));

    const std::vector<ColliderContact> found = contacts();
    ASSERT_EQ(found.size(), 1u);
    const ColliderContact &contact = found.front();
    EXPECT_EQ(contact.body_a.value_or(Entity{}), contact.collider_a);
    EXPECT_EQ(contact.body_b.value_or(Entity{}), contact.collider_b);
    const Eigen::Vector3d b_to_a = (pose(contact.collider_a).translation() - pose(contact.collider_b).translation());
    EXPECT_GT(contact.manifold.normal.dot(b_to_a), 0.0);
    ASSERT_EQ(contact.manifold.points.size(), 1u);
    EXPECT_NEAR(contact.manifold.deepest(), -0.2, 1e-5);
}

TEST_F(WorldPhysicsTest, AColliderMovesWithTheBodyAboveItAndAStaticOneWithNone) {
    const Entity body = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.0));
    const Entity foot = place(Eigen::Vector3d(0.0, 0.0, -1.0), body);
    collide(foot, geometry::Sphere3f(0.25f));
    const Entity ground = place(Eigen::Vector3d(0.0, 0.0, -1.5));
    collide(ground, geometry::Box3f(Eigen::Vector3f(4.0f, 4.0f, 0.6f)));

    const std::vector<ColliderContact> found = contacts();
    ASSERT_EQ(found.size(), 1u);
    const ColliderContact &contact = found.front();
    const bool foot_first = contact.collider_a == foot;
    EXPECT_EQ(foot_first ? contact.collider_b : contact.collider_a, ground);
    EXPECT_EQ((foot_first ? contact.body_a : contact.body_b).value_or(Entity{}), body);
    EXPECT_FALSE(foot_first ? contact.body_b : contact.body_a);
}

TEST_F(WorldPhysicsTest, SeparatedStaticAndSameBodyCollidersDoNotTouch) {
    collide(rigidBody(Eigen::Vector3d(0.0, 0.0, 0.0)), geometry::Sphere3f(0.5f));
    collide(rigidBody(Eigen::Vector3d(3.0, 0.0, 0.0)), geometry::Sphere3f(0.5f));
    collide(place(Eigen::Vector3d(10.0, 0.0, 0.0)), geometry::Sphere3f(0.5f));
    collide(place(Eigen::Vector3d(10.5, 0.0, 0.0)), geometry::Sphere3f(0.5f));
    const Entity body = rigidBody(Eigen::Vector3d(20.0, 0.0, 0.0));
    collide(body, geometry::Sphere3f(0.5f));
    collide(place(Eigen::Vector3d(0.5, 0.0, 0.0), body), geometry::Sphere3f(0.5f));

    EXPECT_TRUE(contacts().empty());
}

TEST_F(WorldPhysicsTest, AColliderPlacedByANonRigidTransformIsAnError) {
    const Entity scaled = world_.create();
    ASSERT_TRUE(world_.emplace(
        scaled, ParentFromLocal{
                    {}, utils::SimilarityTransform<f64, 3>::from(Rotation{}, 2.0, Eigen::Vector3d::Zero()).unwrap()}));
    collide(scaled, geometry::Sphere3f(0.5f));

    EXPECT_TRUE(detectContacts(world_, 0.0).is_err());
}

TEST_F(WorldPhysicsTest, AFreeBodyFallsUnderGravityAndItsForceActsForOneStep) {
    const Entity body = rigidBody(Eigen::Vector3d(0.0, 0.0, 10.0), 2.0);
    world_.write<RigidMotion>(body)->get().force = Eigen::Vector3d(4.0, 0.0, 0.0);
    const f64 dt = 0.1;

    step(dt);
    const RigidMotion &motion = world_.get<RigidMotion>(body)->get();
    EXPECT_NEAR(motion.linear_velocity.z(), -gravity_acc * dt, 1e-12);
    EXPECT_NEAR(motion.linear_velocity.x(), 2.0 * dt, 1e-12);
    EXPECT_TRUE(motion.force.isZero());
    EXPECT_NEAR(pose(body).translation().z(), 10.0 - gravity_acc * dt * dt, 1e-12);

    step(dt);
    EXPECT_NEAR(world_.get<RigidMotion>(body)->get().linear_velocity.x(), 2.0 * dt, 1e-12);
}

TEST_F(WorldPhysicsTest, AParticleFallsUnderGravityKeepingItsOrientation) {
    const Rotation tilted =
        Rotation::from(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX()).toRotationMatrix()).unwrap();
    const Entity body = particle(Eigen::Vector3d(1.0, 2.0, 3.0));
    ASSERT_TRUE(world_.set(body, ParentFromLocal{{}, Rigid::from(tilted, Eigen::Vector3d(1.0, 2.0, 3.0)).unwrap()}));
    const f64 dt = 0.05;

    step(dt);
    EXPECT_NEAR(world_.get<PointMotion>(body)->get().velocity.z(), -gravity_acc * dt, 1e-12);
    EXPECT_NEAR(pose(body).translation().z(), 3.0 - gravity_acc * dt * dt, 1e-12);
    EXPECT_TRUE(pose(body).linear().isApprox(tilted.matrix(), 1e-12));
}

TEST_F(WorldPhysicsTest, ASpinningBodyTurnsAboutItsAngularVelocity) {
    const Entity body = rigidBody(Eigen::Vector3d::Zero());
    world_.write<RigidMotion>(body)->get().angular_velocity = Eigen::Vector3d(0.0, 0.0, 1.0);
    const f64 dt = 0.01;

    for (int i = 0; i < 100; ++i) {
        step(dt);
    }
    const Eigen::Matrix3d turned = Eigen::AngleAxisd(1.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    EXPECT_TRUE(pose(body).linear().isApprox(turned, 1e-3)) << pose(body).linear();
    EXPECT_TRUE(world_.get<RigidMotion>(body)->get().angular_velocity.isApprox(Eigen::Vector3d::UnitZ(), 1e-12));
}

TEST_F(WorldPhysicsTest, ABallComesToRestOnStaticGround) {
    collide(place(Eigen::Vector3d(0.0, 0.0, -0.5)), geometry::Box3f(Eigen::Vector3f(10.0f, 10.0f, 1.0f)));
    const Entity ball = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.7));
    collide(ball, geometry::Sphere3f(0.5f));

    for (int i = 0; i < 200; ++i) {
        step(0.01);
    }
    EXPECT_NEAR(pose(ball).translation().z(), 0.5, 0.02);
    EXPECT_LT(world_.get<RigidMotion>(ball)->get().linear_velocity.norm(), 0.1);
}

TEST_F(WorldPhysicsTest, ABoxTouchesTheGroundAtItsFourCorners) {
    collide(place(Eigen::Vector3d(0.0, 0.0, -0.5)), geometry::Box3f(Eigen::Vector3f(10.0f, 10.0f, 1.0f)));
    collide(rigidBody(Eigen::Vector3d(0.0, 0.0, 0.49)), geometry::Box3f(Eigen::Vector3f::Ones()));

    const std::vector<ColliderContact> found = contacts();
    ASSERT_EQ(found.size(), 1u);
    EXPECT_EQ(found.front().manifold.points.size(), 4u);
}

TEST_F(WorldPhysicsTest, AHeightmapOrMeshOrPlaneOnABodyIsAnError) {
    const Entity body = rigidBody(Eigen::Vector3d::Zero());
    collide(body, geometry::Heightmapf(Eigen::MatrixXf::Zero(2, 2), Eigen::Vector2f::Ones()));
    EXPECT_TRUE(detectContacts(world_, 0.0).is_err());
}

/// Drops a unit cube 1 cm onto `ground` and lets it settle: it must come to rest flat on its face, not rock on a
/// corner.
class RestingBoxTest : public WorldPhysicsTest {
protected:
    void expectRestsFlat(ColliderShape ground, const Eigen::Vector3d &ground_at, ColliderShape shape, f64 rest_height) {
        collide(place(ground_at), std::move(ground));
        const Entity box = rigidBody(Eigen::Vector3d(0.0, 0.0, rest_height + 0.01));
        world_.write<BodyInertia>(box)->get().rotational = Eigen::Matrix3d::Identity() / 6.0;
        collide(box, std::move(shape));
        for (int i = 0; i < 200; ++i) {
            step(0.01);
        }
        EXPECT_NEAR(pose(box).translation().z(), rest_height, 0.01);
        EXPECT_TRUE(pose(box).linear().isApprox(Eigen::Matrix3d::Identity(), 1e-3)) << pose(box).linear();
        EXPECT_LT(world_.get<RigidMotion>(box)->get().linear_velocity.norm(), 0.05);
        EXPECT_LT(world_.get<RigidMotion>(box)->get().angular_velocity.norm(), 0.05);
    }
};

TEST_F(RestingBoxTest, OnABox) {
    expectRestsFlat(geometry::Box3f(Eigen::Vector3f(10.0f, 10.0f, 1.0f)), Eigen::Vector3d(0.0, 0.0, -0.5),
                    geometry::Box3f(Eigen::Vector3f::Ones()), 0.5);
}

TEST_F(RestingBoxTest, OnAPlane) {
    expectRestsFlat(geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()),
                    Eigen::Vector3d::Zero(), geometry::Box3f(Eigen::Vector3f::Ones()), 0.5);
}

TEST_F(RestingBoxTest, OnAHeightmapAcrossItsCells) {
    // 0.25 m cells: the box's face spans many triangles and their flat edges, none of which may tip it
    expectRestsFlat(geometry::Heightmapf(Eigen::MatrixXf::Zero(21, 21), Eigen::Vector2f::Constant(0.25f)),
                    Eigen::Vector3d(0.1, 0.05, 0.0), geometry::Box3f(Eigen::Vector3f::Ones()), 0.5);
}

TEST_F(RestingBoxTest, OnATriangleMesh) {
    std::vector<Eigen::Vector3f> positions;
    std::vector<geometry::PointIndex> corners;
    for (int row = 0; row <= 4; ++row) {
        for (int col = 0; col <= 4; ++col) {
            positions.emplace_back(static_cast<f32>(col) - 2.0f, static_cast<f32>(row) - 2.0f, 0.0f);
        }
    }
    for (u32 row = 0; row < 4; ++row) {
        for (u32 col = 0; col < 4; ++col) {
            const u32 corner = row * 5 + col;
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

TEST_F(RestingBoxTest, ACylinderStandsOnItsCap) {
    expectRestsFlat(geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()),
                    Eigen::Vector3d::Zero(), geometry::Cylinderf(1.0f, 0.4f), 0.5);
}
TEST_F(WorldPhysicsTest, SpinAndRollingFrictionStopACylinderCirclingOnItsRim) {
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
        const RigidMotion &motion = world_.get<RigidMotion>(body)->get();
        return motion.angular_velocity.norm() + motion.linear_velocity.norm();
    };
    EXPECT_EQ(speed(braked), 0.0) << "it came to rest and sleeps";
    EXPECT_GT(speed(free), 0.1);
}

TEST_F(WorldPhysicsTest, ABodyAtRestSleepsUntilPushedOrHit) {
    collide(place(Eigen::Vector3d(0.0, 0.0, -0.5)), geometry::Box3f(Eigen::Vector3f(10.0f, 10.0f, 1.0f)));
    const Entity box = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.5));
    collide(box, geometry::Box3f(Eigen::Vector3f::Ones()));
    const auto velocity = [&] {
        const RigidMotion &motion = world_.get<RigidMotion>(box)->get();
        return (Eigen::Matrix<f64, 6, 1>() << motion.angular_velocity, motion.linear_velocity).finished();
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

TEST_F(WorldPhysicsTest, FrictionTurnsASlidingBallToRolling) {
    collide(place(Eigen::Vector3d(0.0, 0.0, -0.5)), geometry::Box3f(Eigen::Vector3f(10.0f, 10.0f, 1.0f)));
    // A solid ball: 2/5 m r^2 is the 0.1 m `rigidBody` gives it.
    const Entity ball = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.5));
    collide(ball, geometry::Sphere3f(0.5f));
    world_.write<RigidMotion>(ball)->get().linear_velocity = Eigen::Vector3d(1.0, 0.0, 0.0);

    for (int i = 0; i < 100; ++i) {
        step(0.01);
    }
    // Friction at the contact point conserves the angular momentum about it, so the ball rolls at 5/7 of its speed.
    const RigidMotion &motion = world_.get<RigidMotion>(ball)->get();
    EXPECT_NEAR(motion.linear_velocity.x(), 5.0 / 7.0, 0.05);
    EXPECT_NEAR(motion.angular_velocity.y(), motion.linear_velocity.x() / 0.5, 0.1);
}

TEST_F(WorldPhysicsTest, AFrictionlessBallKeepsSlidingWithoutTurning) {
    ContactMaterial ice;
    ice.dynamic_friction = 0.0;
    collide(place(Eigen::Vector3d(0.0, 0.0, -0.5)), geometry::Box3f(Eigen::Vector3f(10.0f, 10.0f, 1.0f)), ice);
    const Entity ball = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.5));
    collide(ball, geometry::Sphere3f(0.5f), ice);
    world_.write<RigidMotion>(ball)->get().linear_velocity = Eigen::Vector3d(1.0, 0.0, 0.0);

    for (int i = 0; i < 100; ++i) {
        step(0.01);
    }
    const RigidMotion &motion = world_.get<RigidMotion>(ball)->get();
    EXPECT_NEAR(motion.linear_velocity.x(), 1.0, 0.02);
    EXPECT_NEAR(motion.angular_velocity.norm(), 0.0, 0.02);
}

TEST_F(WorldPhysicsTest, ABodyTurnsAboutItsCenterOfMassAwayFromItsOrigin) {
    const Entity body = rigidBody(Eigen::Vector3d::Zero());
    world_.write<BodyInertia>(body)->get().center = Eigen::Vector3d(1.0, 0.0, 0.0);
    world_.write<RigidMotion>(body)->get().angular_velocity = Eigen::Vector3d(0.0, 0.0, 1.0);

    for (int i = 0; i < 100; ++i) {
        step(0.01);
    }
    // The center of mass stays over (1, 0) while the origin circles it.
    const Eigen::Vector3d origin = pose(body).translation();
    EXPECT_NEAR(origin.x(), 1.0 - std::cos(1.0), 1e-3);
    EXPECT_NEAR(origin.y(), -std::sin(1.0), 1e-3);
    const Eigen::Vector3d center = pose(body).mapPoint(Eigen::Vector3d(1.0, 0.0, 0.0));
    EXPECT_NEAR(center.x(), 1.0, 1e-9);
    EXPECT_NEAR(center.y(), 0.0, 1e-9);
}

TEST_F(WorldPhysicsTest, APendulumArticulationSwingsUnderGravity) {
    const Entity root = place(Eigen::Vector3d::Zero());
    const Entity pivot = hinge("hinge", root, Eigen::Vector3d(0.0, 0.0, 3.0));
    const Entity bob = link("bob", pivot, Eigen::Vector3d(0.0, 0.0, -1.0));
    ASSERT_TRUE(articulate(world_, root, {bob}));
    EXPECT_EQ(world_.get<Articulation>(root)->get().joints[1], pivot);
    const f64 swing = 0.1;
    world_.write<Articulation>(root)->get().q(0) = swing;
    ASSERT_TRUE(poseLinks(world_, root));

    // A small swing of a unit point mass one meter below its hinge is harmonic at sqrt(g).
    const f64 rate = std::sqrt(gravity_acc / (1.0 + 1e-4));
    const f64 dt = 1e-3;
    const int quarter_period = static_cast<int>(std::round(EIGEN_PI / 2 / rate / dt));
    for (int i = 0; i < quarter_period; ++i) {
        step(dt);
    }
    const Articulation &state = world_.get<Articulation>(root)->get();
    EXPECT_NEAR(state.q(0), 0.0, 0.01);
    EXPECT_NEAR(state.v(0), -swing * rate, 0.01);
    // The bob turns in the hinge, which stays at rest in the root.
    const Eigen::Matrix3d turned = Eigen::AngleAxisd(state.q(0), Eigen::Vector3d::UnitY()).toRotationMatrix();
    EXPECT_TRUE(pose(bob).linear().isApprox(turned, 1e-12)) << pose(bob).linear();
    EXPECT_TRUE(pose(bob).translation().isZero(1e-12));
    EXPECT_TRUE(pose(pivot).translation().isApprox(Eigen::Vector3d(0.0, 0.0, 3.0), 1e-12));
}

TEST_F(WorldPhysicsTest, AnArticulationComesToRestOnStaticGround) {
    collide(place(Eigen::Vector3d(0.0, 0.0, -0.5)), geometry::Box3f(Eigen::Vector3f(10.0f, 10.0f, 1.0f)));
    const Entity root = place(Eigen::Vector3d(0.0, 0.0, 2.0));
    const Entity body = link("body", root);
    collide(place(Eigen::Vector3d::Zero(), body), geometry::Sphere3f(0.5f));
    ASSERT_TRUE(articulate(world_, root, {body}));

    for (int i = 0; i < 300; ++i) {
        step(0.01);
    }
    EXPECT_NEAR(worldPose(body).translation().z(), 0.5, 0.02);
    EXPECT_LT(world_.get<Articulation>(root)->get().v.norm(), 0.1);
}

TEST_F(WorldPhysicsTest, AFreeLinkTumblingAboutItsOffsetCenterFallsStraightAndKeepsItsSpin) {
    const Entity root = place(Eigen::Vector3d(0.0, 0.0, 10.0));
    const Eigen::Vector3d center(0.2, 0.0, 0.0);
    const Entity body = place(Eigen::Vector3d::Zero(), root);
    ASSERT_TRUE(world_.emplace(body, world::Name{"body"}));
    ASSERT_TRUE(world_.emplace(body, BodyInertia{1.0, Eigen::Vector3d(1e-3, 5e-3, 5e-3).asDiagonal(), center}));
    ASSERT_TRUE(articulate(world_, root, {body}));
    // Spinning about y through the center of mass: the floating joint's twist is angular then linear, in the link's
    // frame at its origin, which circles the still center.
    const Eigen::Vector3d spin(0.0, 10.0, 0.0);
    Articulation state = world_.get<Articulation>(root)->get();
    state.v.head<3>() = spin;
    state.v.segment<3>(3) = -spin.cross(center);
    ASSERT_TRUE(world_.set(root, state));

    for (int i = 0; i < 1000; ++i) {
        step(0.001);
    }
    // Free fall moves the center of mass straight down whatever the spin; turning the twist twice, once by the bias
    // and once on re-expressing it, would swing the center about and pump energy into the spin. Stepping the origin
    // along its tangent as it circles the center drifts the center by (w h)^2 r / 2 a step, a centimeter here.
    const Eigen::Vector3d at = worldPose(body).linear() * center + worldPose(body).translation();
    EXPECT_NEAR(at.x(), 0.2, 0.02);
    EXPECT_NEAR(at.y(), 0.0, 1e-9);
    EXPECT_NEAR(world_.get<Articulation>(root)->get().v.head<3>().norm(), 10.0, 1e-6);
}

TEST_F(WorldPhysicsTest, AJointStopHoldsItsLinkAtTheLimit) {
    const Entity root = place(Eigen::Vector3d::Zero());
    kinematics::JointLimit limit;
    limit.lower = -0.2;
    limit.upper = 0.2;
    const Entity pivot = hinge("hinge", root, Eigen::Vector3d(0.0, 0.0, 3.0), limit);
    ASSERT_TRUE(articulate(world_, root, {link("bob", pivot, Eigen::Vector3d(0.0, 0.0, -1.0))}));
    // Free, it would swing out to about 0.64 rad.
    world_.write<Articulation>(root)->get().v(0) = 2.0;

    f64 widest = 0.0;
    for (int i = 0; i < 2000; ++i) {
        step(1e-3);
        widest = std::max(widest, std::abs(world_.get<Articulation>(root)->get().q(0)));
    }
    EXPECT_LT(widest, 0.2 + 1e-3);
    EXPECT_GT(widest, 0.2 - 1e-3);
}

TEST_F(WorldPhysicsTest, ACompliantBallSinksByItsWeightOverItsStiffness) {
    collide(place(Eigen::Vector3d(0.0, 0.0, -0.5)), geometry::Box3f(Eigen::Vector3f(10.0f, 10.0f, 1.0f)));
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

TEST_F(WorldPhysicsTest, AFastBallLandsWithinAStepWithoutBouncing) {
    collide(place(Eigen::Vector3d(0.0, 0.0, -0.5)), geometry::Box3f(Eigen::Vector3f(10.0f, 10.0f, 1.0f)));
    const Entity ball = rigidBody(Eigen::Vector3d(0.0, 0.0, 1.0));
    collide(ball, geometry::Sphere3f(0.5f));
    world_.write<RigidMotion>(ball)->get().linear_velocity = Eigen::Vector3d(0.0, 0.0, -8.0);

    f64 lowest = 1.0;
    f64 rising = 0.0;
    for (int i = 0; i < 50; ++i) {
        step(0.01);
        lowest = std::min(lowest, pose(ball).translation().z());
        rising = std::max(rising, world_.get<RigidMotion>(ball)->get().linear_velocity.z());
    }
    EXPECT_GT(lowest, 0.5 - 1e-3);
    EXPECT_LT(rising, 0.05);
}

TEST_F(WorldPhysicsTest, ABallBouncesByItsRestitutionOnlyAboveTheBounceSpeed) {
    ContactMaterial bouncy;
    bouncy.restitution = 0.5;
    collide(place(Eigen::Vector3d(0.0, 0.0, -0.5)), geometry::Box3f(Eigen::Vector3f(10.0f, 10.0f, 1.0f)), bouncy);
    const auto rising = [&](f64 speed) {
        const Entity ball = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.52));
        collide(ball, geometry::Sphere3f(0.5f), bouncy);
        world_.write<RigidMotion>(ball)->get().linear_velocity = Eigen::Vector3d(0.0, 0.0, -speed);
        f64 fastest = 0.0;
        for (int i = 0; i < 30; ++i) {
            step(0.005);
            fastest = std::max(fastest, world_.get<RigidMotion>(ball)->get().linear_velocity.z());
        }
        EXPECT_TRUE(world_.destroy(ball));
        return fastest;
    };
    EXPECT_NEAR(rising(4.0), 0.5 * (4.0 + gravity_acc * 0.005), 0.1);
    EXPECT_LT(rising(0.5 * bounce_speed), 0.05);
}

TEST_F(WorldPhysicsTest, RollingFrictionStopsARollingBallWhereItsWorkTakesItsEnergy) {
    ContactMaterial rubber;
    rubber.rolling_friction = 0.02;
    collide(place(Eigen::Vector3d(0.0, 0.0, -0.5)), geometry::Box3f(Eigen::Vector3f(20.0f, 20.0f, 1.0f)), rubber);
    // A solid ball: 2/5 m r^2 is the 0.1 m `rigidBody` gives it.
    const Entity ball = rigidBody(Eigen::Vector3d(0.0, 0.0, 0.5));
    collide(ball, geometry::Sphere3f(0.5f), rubber);
    RigidMotion &motion = world_.write<RigidMotion>(ball)->get();
    motion.linear_velocity = Eigen::Vector3d(1.0, 0.0, 0.0);
    motion.angular_velocity = Eigen::Vector3d(0.0, 2.0, 0.0);

    for (int i = 0; i < 500; ++i) {
        step(0.01);
    }
    EXPECT_LT(world_.get<RigidMotion>(ball)->get().linear_velocity.norm(), still_speed);
    // The rolling torque mu_r m g decelerates the rolling ball at mu_r g / (r (1 + 2/5)).
    const f64 deceleration = 0.02 * gravity_acc / (0.5 * 1.4);
    EXPECT_NEAR(pose(ball).translation().x(), 1.0 / (2.0 * deceleration), 0.15);
}

TEST_F(WorldPhysicsTest, TorsionalFrictionStopsASpinningBallAndNoneKeepsItSpinning) {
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
    EXPECT_LT(world_.get<RigidMotion>(braked)->get().angular_velocity.norm(), still_spin);
    EXPECT_NEAR(world_.get<RigidMotion>(free)->get().angular_velocity.z(), 2.0, 0.02);
}

TEST_F(WorldPhysicsTest, CollidersWithinTheMarginTouchAndANegativeMarginIsAnError) {
    collide(rigidBody(Eigen::Vector3d(0.0, 0.0, 0.0)), geometry::Sphere3f(0.5f));
    collide(rigidBody(Eigen::Vector3d(1.05, 0.0, 0.0)), geometry::Sphere3f(0.5f));

    EXPECT_TRUE(contacts().empty());
    const std::vector<ColliderContact> found = contacts(0.1);
    ASSERT_EQ(found.size(), 1u);
    EXPECT_NEAR(found.front().manifold.deepest(), 0.05, 1e-5);
    EXPECT_TRUE(contacts(0.04).empty());
    EXPECT_TRUE(detectContacts(world_, -0.1).is_err());
}

TEST_F(WorldPhysicsTest, ArticulateStartsAFloatingLinkWhereItIsPlacedInTheRoot) {
    const Entity root = place(Eigen::Vector3d(0.0, 0.0, 1.0));
    const Entity body = link("body", root);
    const Eigen::Matrix3d tilt = Eigen::AngleAxisd(0.4, Eigen::Vector3d(1.0, 2.0, 0.0).normalized()).toRotationMatrix();
    const Rigid placed = Rigid::from(Rotation::from(tilt).unwrap(), Eigen::Vector3d(0.5, -0.2, 0.3)).unwrap();
    ASSERT_TRUE(world_.set(body, ParentFromLocal{root, placed}));
    const Entity hip = hinge("hip", body, Eigen::Vector3d(0.1, 0.0, 0.0));
    const Entity leg = link("leg", hip);

    ASSERT_TRUE(articulate(world_, root, {body, leg}));
    EXPECT_TRUE(pose(body).linear().isApprox(tilt, 1e-12));
    EXPECT_TRUE(pose(body).translation().isApprox(placed.translation(), 1e-12));
}

TEST_F(WorldPhysicsTest, ArticulateNeedsNamedLinksWithInertiaBelowTheRoot) {
    const Entity root = place(Eigen::Vector3d::Zero());
    const Entity unnamed = place(Eigen::Vector3d::Zero(), root);
    ASSERT_TRUE(world_.emplace(unnamed, BodyInertia{1.0}));
    EXPECT_TRUE(articulate(world_, root, {unnamed}).is_err());

    const Entity weightless = place(Eigen::Vector3d::Zero(), root);
    ASSERT_TRUE(world_.emplace(weightless, world::Name{"weightless"}));
    EXPECT_TRUE(articulate(world_, root, {weightless}).is_err());

    EXPECT_TRUE(articulate(world_, root, {link("twin", root), link("twin", root)}).is_err());
    EXPECT_TRUE(articulate(world_, root, {link(kinematics::Skeleton::base_link, root)}).is_err());
    EXPECT_TRUE(articulate(world_, root, {link("stray", place(Eigen::Vector3d::Zero()))}).is_err());
    const Entity parent = link("parent", root);
    EXPECT_TRUE(articulate(world_, root, {parent, link("unjointed", parent)}).is_err());
    const Entity shared = hinge("shared", parent);
    EXPECT_TRUE(articulate(world_, root, {parent, link("left", shared), link("right", shared)}).is_err());
    const Entity nameless = hinge("nameless", parent);
    ASSERT_TRUE(world_.remove<world::Name>(nameless));
    EXPECT_TRUE(articulate(world_, root, {parent, link("unnamed_joint", nameless)}).is_err());
    EXPECT_TRUE(
        articulate(world_, root, {link("stray_joint", hinge("stray", place(Eigen::Vector3d::Zero())))}).is_err());
    EXPECT_FALSE(world_.has<Articulation>(root));

    EXPECT_TRUE(articulate(world_, root, {link("free", root)}));
    EXPECT_EQ(world_.get<Articulation>(root)->get().model->degreeOfFreedom(), 6);
}

TEST_F(WorldPhysicsTest, ABodyMustHaveInertiaAndSitInWorldSpace) {
    const Entity body = place(Eigen::Vector3d::Zero());
    ASSERT_TRUE(world_.emplace(body, RigidMotion{}));
    EXPECT_TRUE(simulate(world_, {}, 0.01).is_err());
    ASSERT_TRUE(world_.emplace(body, BodyInertia{0.0}));
    EXPECT_TRUE(simulate(world_, {}, 0.01).is_err());
    ASSERT_TRUE(world_.set(body, BodyInertia{1.0}));
    EXPECT_TRUE(simulate(world_, {}, 0.01));

    const Entity nested = particle(Eigen::Vector3d::Zero());
    ASSERT_TRUE(world_.set(nested, ParentFromLocal{body, Rigid{}}));
    EXPECT_TRUE(simulate(world_, {}, 0.01).is_err());
}

TEST_F(WorldPhysicsTest, AFreeBodyIsOneKindWithMassPlacedRigidlyInWorldSpace) {
    const auto rejection = [&](Entity entity) {
        auto cast = FreeBody::cast(world_, entity);
        return cast ? std::string() : std::move(cast).unwrap_err();
    };
    const Entity body = rigidBody(Eigen::Vector3d(1.0, 2.0, 3.0), 2.0);
    ASSERT_TRUE(FreeBody::cast(world_, body));
    EXPECT_TRUE(FreeBody::cast(world_, body).unwrap().rigid());
    EXPECT_EQ(FreeBody::cast(world_, body).unwrap().worldFromBody().translation(), Eigen::Vector3d(1.0, 2.0, 3.0));
    EXPECT_FALSE(FreeBody::cast(world_, particle(Eigen::Vector3d::Zero())).unwrap().rigid());

    ASSERT_TRUE(world_.emplace(body, PointMotion{}));
    EXPECT_NE(rejection(body).find("more than one of"), std::string::npos) << rejection(body);
    ASSERT_TRUE(world_.remove<PointMotion>(body));
    ASSERT_TRUE(world_.set(body, BodyInertia{0.0}));
    EXPECT_NE(rejection(body).find("mass that is not positive"), std::string::npos) << rejection(body);
    ASSERT_TRUE(world_.remove<BodyInertia>(body));
    EXPECT_NE(rejection(body).find("has no " + world::typeName<BodyInertia>()), std::string::npos) << rejection(body);
    ASSERT_TRUE(world_.set(body, BodyInertia{1.0}));

    const Entity parent = place(Eigen::Vector3d::Zero());
    ASSERT_TRUE(world_.set(body, ParentFromLocal{parent, Rigid{}}));
    EXPECT_NE(rejection(body).find("not placed in world space"), std::string::npos) << rejection(body);
    ASSERT_TRUE(world_.destroy(parent));
    EXPECT_TRUE(FreeBody::cast(world_, body)) << rejection(body);
    ASSERT_TRUE(world_.set(
        body, ParentFromLocal{
                  {}, utils::SimilarityTransform<f64, 3>::from(Rotation{}, 2.0, Eigen::Vector3d::Zero()).unwrap()}));
    EXPECT_NE(rejection(body).find("not placed by a rigid transform"), std::string::npos) << rejection(body);
    EXPECT_NE(rejection(place(Eigen::Vector3d::Zero())).find("has none of " + world::typeName<RigidMotion>()),
              std::string::npos);
}

TEST_F(WorldPhysicsTest, AnArticulationRootMatchesItsModelAndKeepsZUp) {
    const auto rejection = [&](Entity entity) {
        auto cast = ArticulationRoot::cast(world_, entity);
        return cast ? std::string() : std::move(cast).unwrap_err();
    };
    const Entity root = place(Eigen::Vector3d(0.0, 0.0, 1.0));
    ASSERT_TRUE(articulate(world_, root, {link("bob", hinge("hinge", root))}));
    ASSERT_TRUE(ArticulationRoot::cast(world_, root)) << rejection(root);
    EXPECT_EQ(ArticulationRoot::cast(world_, root).unwrap().worldFromRoot().translation(),
              Eigen::Vector3d(0.0, 0.0, 1.0));

    const Rotation tilted =
        Rotation::from(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX()).toRotationMatrix()).unwrap();
    ASSERT_TRUE(world_.set(root, ParentFromLocal{{}, Rigid::from(tilted, Eigen::Vector3d::Zero()).unwrap()}));
    EXPECT_NE(rejection(root).find("+z up"), std::string::npos) << rejection(root);
    ASSERT_TRUE(world_.set(root, ParentFromLocal{{}, Rigid{}}));
    ASSERT_TRUE(ArticulationRoot::cast(world_, root)) << rejection(root);

    world_.write<Articulation>(root)->get().q.resize(0);
    EXPECT_NE(rejection(root).find("does not match its model"), std::string::npos) << rejection(root);
    world_.write<Articulation>(root)->get().model.reset();
    EXPECT_NE(rejection(root).find("without a model"), std::string::npos) << rejection(root);
    ASSERT_TRUE(world_.emplace(root, RigidMotion{}));
    EXPECT_NE(rejection(root).find("more than one of"), std::string::npos) << rejection(root);
    EXPECT_NE(rejection(rigidBody(Eigen::Vector3d::Zero())).find("has no " + world::typeName<Articulation>()),
              std::string::npos);
}

TEST_F(WorldPhysicsTest, EveryBodyStepsAndTheFirstWrongOneFailsTheStep) {
    const Entity body = rigidBody(Eigen::Vector3d(0.0, 0.0, 10.0));
    const Entity mote = particle(Eigen::Vector3d(0.0, 0.0, 10.0));
    step(0.1);
    EXPECT_LT(world_.get<RigidMotion>(body)->get().linear_velocity.z(), 0.0);
    EXPECT_LT(world_.get<PointMotion>(mote)->get().velocity.z(), 0.0);

    ASSERT_TRUE(world_.emplace(mote, RigidMotion{}));
    const auto stepped = simulate(world_, {}, 0.1);
    ASSERT_TRUE(stepped.is_err());
    EXPECT_EQ(stepped.unwrap_err().rfind("body " + world::describe(mote), 0), 0U) << stepped.unwrap_err();
}

TEST_F(WorldPhysicsTest, AColliderMovesWithTheNearestBodyAboveIt) {
    const Entity root = place(Eigen::Vector3d::Zero());
    const Entity bob = link("bob", hinge("hinge", root));
    const Entity foot = place(Eigen::Vector3d::Zero(), place(Eigen::Vector3d::Zero(), bob));
    ASSERT_TRUE(articulate(world_, root, {bob}));
    EXPECT_EQ(colliderBody(world_, foot).value_or(Entity{}), root);
    EXPECT_FALSE(colliderBody(world_, place(Eigen::Vector3d::Zero())));
}

} // namespace
} // namespace physics
} // namespace vernon

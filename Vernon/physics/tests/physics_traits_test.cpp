#include "physics/articulation.h"
#include "physics/physics_traits.h"
#include "world/name.h"
#include "world/transform_hierarchy.h"

#include <Eigen/Geometry>
#include <gtest/gtest.h>

namespace vernon {
namespace physics {
namespace {

using world::Entity;
using Rotation = utils::Rotation<f64, 3>;
using Rigid = utils::RigidTransform<f64, 3>;

class PhysicsTraitsTest : public ::testing::Test {
protected:
    PhysicsTraitsTest() { world_.addDerivation<TransformHierarchy>(); }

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

    Entity particle(const Eigen::Vector3d &position) {
        const Entity body = place(position);
        EXPECT_TRUE(world_.emplace(body, BodyInertia{1.0}));
        EXPECT_TRUE(world_.emplace(body, PointMotion{}));
        return body;
    }

    const Rigid &pose(Entity entity) const {
        return transformAs<Rigid>(world_.get<ParentFromLocal>(entity)->get().transform)
            .expect("a body keeps a rigid pose")
            .get();
    }

    /// A link named `name` below `parent`.
    Entity link(const std::string &name, Entity parent) {
        const Entity entity = place(Eigen::Vector3d::Zero(), parent);
        EXPECT_TRUE(world_.emplace(entity, world::Name{name}));
        EXPECT_TRUE(world_.emplace(entity, BodyInertia{1.0, Eigen::Matrix3d::Identity() * 1e-4}));
        return entity;
    }

    /// A hinge about y named `name`, resting at `position` in `parent`.
    Entity hinge(const std::string &name, Entity parent, const Eigen::Vector3d &position = Eigen::Vector3d::Zero()) {
        const Entity entity = place(position, parent);
        EXPECT_TRUE(world_.emplace(entity, world::Name{name}));
        EXPECT_TRUE(world_.emplace(entity, Joint{kinematics::RevoluteJointParam(Eigen::Vector3f::UnitY())}));
        return entity;
    }

    world::World world_{world::WorldOptions{1}};
};

TEST_F(PhysicsTraitsTest, ArticulateNamesEachLinksJointAndPosesItsLinks) {
    const Entity root = place(Eigen::Vector3d::Zero());
    const Entity pivot = hinge("hinge", root, Eigen::Vector3d(0.0, 0.0, 3.0));
    const Entity bob = link("bob", pivot);
    ASSERT_TRUE(articulate(world_, root, {bob}));
    EXPECT_EQ(world_.get<Articulation>(root)->get().joints[1], pivot);

    world_.write<Articulation>(root)->get().q(0) = 0.1;
    ASSERT_TRUE(poseLinks(world_, root));
    // The bob turns in the hinge, which stays at rest in the root.
    const Eigen::Matrix3d turned = Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitY()).toRotationMatrix();
    EXPECT_TRUE(pose(bob).linear().isApprox(turned, 1e-12)) << pose(bob).linear();
    EXPECT_TRUE(pose(bob).translation().isZero(1e-12));
    EXPECT_TRUE(pose(pivot).translation().isApprox(Eigen::Vector3d(0.0, 0.0, 3.0), 1e-12));
}

TEST_F(PhysicsTraitsTest, ArticulateStartsAFloatingLinkWhereItIsPlacedInTheRoot) {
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

TEST_F(PhysicsTraitsTest, ArticulateNeedsNamedLinksWithInertiaBelowTheRoot) {
    const Entity root = place(Eigen::Vector3d::Zero());
    const Entity unnamed = place(Eigen::Vector3d::Zero(), root);
    ASSERT_TRUE(world_.emplace(unnamed, BodyInertia{1.0}));
    EXPECT_TRUE(articulate(world_, root, {unnamed}).is_err());

    const Entity weightless = place(Eigen::Vector3d::Zero(), root);
    ASSERT_TRUE(world_.emplace(weightless, world::Name{"weightless"}));
    EXPECT_TRUE(articulate(world_, root, {weightless}).is_err());

    EXPECT_TRUE(articulate(world_, root, {link("twin", root), link("twin", root)}).is_err());
    EXPECT_TRUE(articulate(world_, root, {link(kinematics::LinkTree::base_link, root)}).is_err());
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

TEST_F(PhysicsTraitsTest, AFreeBodyIsOneKindWithMassPlacedRigidlyInWorldSpace) {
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
    ASSERT_TRUE(world_.set(body, BodyInertia{1.0}));
    EXPECT_NE(rejection(body).find("not positive definite"), std::string::npos) << rejection(body);
    ASSERT_TRUE(world_.remove<BodyInertia>(body));
    EXPECT_NE(rejection(body).find("has no " + world::typeName<BodyInertia>()), std::string::npos) << rejection(body);
    ASSERT_TRUE(world_.set(body, BodyInertia{1.0, Eigen::Matrix3d::Identity() * 0.1}));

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

TEST_F(PhysicsTraitsTest, AnArticulationRootMatchesItsModelAndKeepsZUp) {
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

TEST_F(PhysicsTraitsTest, AColliderMovesWithTheNearestBodyAboveIt) {
    const Entity body = rigidBody(Eigen::Vector3d::Zero());
    EXPECT_EQ(colliderBody(world_, place(Eigen::Vector3d(0.0, 0.0, -1.0), body)).value_or(Entity{}), body);
    EXPECT_EQ(colliderBody(world_, body).value_or(Entity{}), body);

    const Entity root = place(Eigen::Vector3d::Zero());
    const Entity bob = link("bob", hinge("hinge", root));
    const Entity foot = place(Eigen::Vector3d::Zero(), place(Eigen::Vector3d::Zero(), bob));
    ASSERT_TRUE(articulate(world_, root, {bob}));
    EXPECT_EQ(colliderBody(world_, foot).value_or(Entity{}), root);
    EXPECT_FALSE(colliderBody(world_, place(Eigen::Vector3d::Zero())));
}

TEST(MovableShapeTest, OnlyAShapeBoundingAVolumeMovesWithABody) {
    EXPECT_TRUE(movable(geometry::Sphere3f(0.5f)));
    EXPECT_TRUE(movable(geometry::Box3f(Eigen::Vector3f::Ones())));
    EXPECT_FALSE(movable(geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ())));
    EXPECT_FALSE(movable(geometry::Heightmapf(Eigen::MatrixXf::Zero(2, 2), Eigen::Vector2f::Ones())));
}

} // namespace
} // namespace physics
} // namespace vernon

#include "world/owned_by.h"
#include "world/transform_hierarchy.h"

#include <Eigen/Geometry>
#include <gtest/gtest.h>

namespace vernon {
namespace {

using world::Entity;
using world::OwnedBy;
using world::World;
using Vector = Eigen::Vector3d;
using Rotation = utils::Rotation<f64, 3>;
using Rigid = utils::RigidTransform<f64, 3>;
using Similarity = utils::SimilarityTransform<f64, 3>;
using VectorScale = utils::VectorScaleTransform<f64, 3>;
using Affine = utils::AffineTransform<f64, 3>;

Rotation about(const Vector &axis, f64 radians) {
    return Rotation::from(Eigen::AngleAxisd(radians, axis.normalized()).toRotationMatrix()).unwrap();
}

class TransformHierarchyTest : public ::testing::Test {
protected:
    TransformHierarchyTest() { world_.addDerivation<TransformHierarchy>(); }

    Entity spawn(SpaceTransform parent_from_local, Entity parent = {}) {
        const Entity entity = world_.create();
        EXPECT_TRUE(world_.emplace(entity, ParentFromLocal{parent, std::move(parent_from_local)}));
        return entity;
    }

    void relocate(Entity entity, SpaceTransform parent_from_local) {
        const Entity parent = world_.get<ParentFromLocal>(entity)->get().parent;
        ASSERT_TRUE(world_.set(entity, ParentFromLocal{parent, std::move(parent_from_local)}));
    }

    const SpaceTransform &worldFromLocal(Entity entity) const {
        return world_.get<WorldFromLocal>(entity).expect("a transformed entity has a world transform").get().transform;
    }

    template <typename Kind> bool worldIs(Entity entity) const {
        return std::holds_alternative<Kind>(worldFromLocal(entity));
    }

    Eigen::Matrix4d matrix(Entity entity) const { return utils::matrix(worldFromLocal(entity)); }

    void expectValid() {
        auto valid = world_.validate();
        ASSERT_TRUE(valid) << valid.unwrap_err();
    }

    World world_{world::WorldOptions{1}};
};

TEST_F(TransformHierarchyTest, WorldTransformsKeepTheNarrowestKindTheChainAllows) {
    const Rigid root_from_local = Rigid::from(about(Vector::UnitZ(), 0.2), Vector(1.0, 2.0, 0.0)).unwrap();
    const Entity root = spawn(root_from_local);
    const Entity child =
        spawn(Similarity::from(about(Vector::UnitX(), -0.1), 2.0, Vector(3.0, 0.0, 1.0)).unwrap(), root);
    const Entity grandchild = spawn(
        VectorScale::from(about(Vector::UnitY(), 0.3), Vector(2.0, 0.5, 1.0), Vector(0.0, 4.0, 0.0)).unwrap(), child);
    expectValid();
    EXPECT_TRUE(worldIs<Rigid>(root));
    EXPECT_TRUE(worldIs<Similarity>(child));
    EXPECT_TRUE(worldIs<VectorScale>(grandchild));
    const Eigen::Matrix4d grandchild_from_local =
        utils::matrix(world_.get<ParentFromLocal>(grandchild)->get().transform);
    EXPECT_TRUE(matrix(grandchild).isApprox(matrix(child) * grandchild_from_local, 1e-12));

    relocate(child,
             VectorScale::from(about(Vector::UnitX(), -0.1), Vector(3.0, 0.5, 1.0), Vector(3.0, 0.0, 1.0)).unwrap());
    expectValid();
    EXPECT_TRUE(worldIs<VectorScale>(child));
    EXPECT_TRUE(worldIs<Affine>(grandchild));
    const Eigen::Matrix4d child_from_local = utils::matrix(world_.get<ParentFromLocal>(child)->get().transform);
    EXPECT_TRUE(matrix(child).isApprox(root_from_local.matrix() * child_from_local, 1e-12));
    EXPECT_TRUE(matrix(grandchild).isApprox(matrix(child) * grandchild_from_local, 1e-12));
    EXPECT_TRUE(transformAs<Rigid>(worldFromLocal(root)));
    EXPECT_FALSE(transformAs<Rigid>(worldFromLocal(child)));
}

TEST_F(TransformHierarchyTest, ReparentingRecomputesDescendants) {
    const Entity rigid_root = spawn(Rigid::from(about(Vector::UnitZ(), 0.2), Vector(1.0, 2.0, 0.0)).unwrap());
    const Entity affine_root =
        spawn(Affine::from((Eigen::Matrix3d() << 1.0, 0.4, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0).finished(),
                           Vector(-2.0, 1.0, 0.0))
                  .unwrap());
    const Entity child = spawn(Rigid::from(about(Vector::UnitZ(), -0.1), Vector(3.0, 0.0, 0.0)).unwrap(), rigid_root);
    const Entity grandchild =
        spawn(Similarity::from(about(Vector::UnitZ(), 0.3), 2.0, Vector(0.0, 4.0, 0.0)).unwrap(), child);
    expectValid();
    EXPECT_TRUE(worldIs<Rigid>(child));
    EXPECT_TRUE(worldIs<Similarity>(grandchild));

    ASSERT_TRUE(world_.set(child, ParentFromLocal{affine_root, world_.get<ParentFromLocal>(child)->get().transform}));
    expectValid();
    EXPECT_TRUE(worldIs<Affine>(child));
    EXPECT_TRUE(worldIs<Affine>(grandchild));
    const Eigen::Matrix4d child_from_local = utils::matrix(world_.get<ParentFromLocal>(child)->get().transform);
    EXPECT_TRUE(matrix(child).isApprox(matrix(affine_root) * child_from_local, 1e-12));
}

TEST_F(TransformHierarchyTest, ChildrenOfUnplacedParentsAreUnplaced) {
    const Entity parent = world_.create();
    const Entity child = spawn(Rigid::from(Rotation{}, Vector(0.0, 2.0, 0.0)).unwrap(), parent);
    const Entity grandchild = spawn(Rigid::from(Rotation{}, Vector(0.0, 0.0, 3.0)).unwrap(), child);
    expectValid();
    EXPECT_FALSE(world_.has<WorldFromLocal>(child));
    EXPECT_FALSE(world_.has<WorldFromLocal>(grandchild));

    ASSERT_TRUE(world_.emplace(parent, ParentFromLocal{{}, Rigid::from(Rotation{}, Vector(1.0, 0.0, 0.0)).unwrap()}));
    expectValid();
    EXPECT_TRUE(matrix(grandchild).col(3).head<3>().isApprox(Vector(1.0, 2.0, 3.0)));

    ASSERT_TRUE(world_.remove<ParentFromLocal>(child));
    expectValid();
    EXPECT_FALSE(world_.has<WorldFromLocal>(child));
    EXPECT_FALSE(world_.has<WorldFromLocal>(grandchild));
}

TEST_F(TransformHierarchyTest, DestroyingASpatialParentLeavesItsChildrenWhereTheyWere) {
    const Entity parent = spawn(Rigid::from(about(Vector::UnitZ(), 0.7), Vector(1.0, 0.0, 0.0)).unwrap());
    const Entity child =
        spawn(Similarity::from(about(Vector::UnitX(), 0.2), 2.0, Vector(0.0, 2.0, 0.0)).unwrap(), parent);
    const Entity grandchild = spawn(Rigid::from(Rotation{}, Vector(0.0, 0.0, 3.0)).unwrap(), child);
    const Entity part = spawn(Rigid::from(Rotation{}, Vector(5.0, 0.0, 0.0)).unwrap(), parent);
    ASSERT_TRUE(world_.emplace(part, OwnedBy{parent}));
    expectValid();
    const Eigen::Matrix4d child_was = matrix(child);
    const Eigen::Matrix4d grandchild_was = matrix(grandchild);

    ASSERT_TRUE(world_.destroy(parent));
    EXPECT_FALSE(world_.alive(part));
    const ParentFromLocal &detached = world_.get<ParentFromLocal>(child)->get();
    EXPECT_FALSE(detached.parent.valid());
    EXPECT_TRUE(std::holds_alternative<Similarity>(detached.transform));
    expectValid();
    EXPECT_TRUE(matrix(child).isApprox(child_was, 1e-12));
    EXPECT_TRUE(matrix(grandchild).isApprox(grandchild_was, 1e-12));
    EXPECT_EQ(world_.get<ParentFromLocal>(grandchild)->get().parent, child);
}

TEST_F(TransformHierarchyTest, AParentMovedThenDestroyedLeavesItsChildrenWhereItsLastMovePutThem) {
    const Entity parent = spawn(Rigid::from(Rotation{}, Vector(1.0, 0.0, 0.0)).unwrap());
    const Entity child = spawn(Rigid::from(Rotation{}, Vector(0.0, 2.0, 0.0)).unwrap(), parent);
    EXPECT_TRUE(matrix(child).col(3).head<3>().isApprox(Vector(1.0, 2.0, 0.0)));

    relocate(parent, Rigid::from(about(Vector::UnitZ(), 0.5 * EIGEN_PI), Vector(5.0, 0.0, 0.0)).unwrap());
    ASSERT_TRUE(world_.destroy(parent));
    EXPECT_TRUE(matrix(child).col(3).head<3>().isApprox(Vector(3.0, 0.0, 0.0), 1e-12));
}

TEST_F(TransformHierarchyTest, MirroredParentsMirrorTheirChildren) {
    const Entity parent = spawn(VectorScale::from(Rotation{}, Vector(-1.0, 1.0, 1.0), Vector(1.0, 0.0, 0.0)).unwrap());
    const Entity child = spawn(Rigid::from(Rotation{}, Vector(2.0, 3.0, 0.0)).unwrap(), parent);
    expectValid();
    EXPECT_TRUE(worldIs<Affine>(child));
    EXPECT_LT((matrix(child).topLeftCorner<3, 3>().determinant()), 0.0);
    EXPECT_TRUE(matrix(child).col(3).head<3>().isApprox(Vector(-1.0, 3.0, 0.0)));
    const Vector point_in_child(1.0, 2.0, 3.0);
    EXPECT_TRUE(utils::mapPoint(destinationFromSource(world_, parent, child).expect("both are placed"), point_in_child)
                    .isApprox(Vector(3.0, 5.0, 3.0), 1e-12));
}

TEST_F(TransformHierarchyTest, DestinationFromSourceMapsPointsWithoutMovingThem) {
    const Entity a = spawn(Rigid::from(about(Vector::UnitZ(), 0.5), Vector(2.0, 1.0, 0.0)).unwrap());
    const Entity b = spawn(Similarity::from(about(Vector::UnitY(), -0.2), 1.5, Vector(-1.0, 3.0, 2.0)).unwrap());
    const Entity untransformed = world_.create();
    expectValid();
    const Vector point_in_b(4.0, -2.0, 1.0);
    const SpaceTransform a_from_b = destinationFromSource(world_, a, b).expect("both have world transforms");
    EXPECT_TRUE(std::holds_alternative<Similarity>(a_from_b));
    EXPECT_TRUE(utils::mapPoint(worldFromLocal(a), utils::mapPoint(a_from_b, point_in_b))
                    .isApprox(utils::mapPoint(worldFromLocal(b), point_in_b), 1e-12));
    EXPECT_FALSE(destinationFromSource(world_, a, untransformed));
}

} // namespace
} // namespace vernon

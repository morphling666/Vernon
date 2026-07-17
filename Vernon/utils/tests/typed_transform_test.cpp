#include "utils/typed_transform.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <type_traits>

namespace {

using namespace vernon::utils;

// NOLINTBEGIN(readability-identifier-length, readability-magic-numbers)

using T = double;
constexpr int dimension = 2;
using Vector = Eigen::Vector<T, dimension>;
using Matrix = Eigen::Matrix<T, dimension, dimension>;
using Rot = Rotation<T, dimension>;
using Rigid = RigidTransform<T, dimension>;
using Similarity = SimilarityTransform<T, dimension>;
using VectorScale = VectorScaleTransform<T, dimension>;
using Affine = AffineTransform<T, dimension>;
using Variant = TransformVariant<T, dimension>;
using Node = FrameNode<T, dimension>;

template <typename Transform, typename... Args> Transform makeTransform(Args &&...args) {
    return Transform::from(std::forward<Args>(args)...).unwrap();
}

Rot rotation(T radians) {
    Matrix matrix;
    matrix << std::cos(radians), -std::sin(radians), std::sin(radians), std::cos(radians);
    return makeTransform<Rot>(matrix);
}

TEST(TypedTransformTest, RejectsValuesOutsideDeclaredManifold) {
    Matrix reflection = Matrix::Identity();
    reflection(0, 0) = -1;
    const Vector negative_scale(1.0, -1.0);
    EXPECT_EQ(Rot::from(reflection).unwrap_err(), TransformError::InvalidRotation);
    EXPECT_EQ(Similarity::from(Rot{}, 0.0).unwrap_err(), TransformError::NonPositiveScale);
    EXPECT_EQ(VectorScale::from(Rot{}, negative_scale).unwrap_err(), TransformError::NonPositiveScale);
    EXPECT_EQ(Affine::from(reflection).unwrap_err(), TransformError::NonPositiveDeterminant);
}

TEST(TypedTransformTest, CompileTimeCompositionUsesConservativeClosure) {
    static_assert(std::is_same_v<compose_result_t<Rigid, Rigid>, Rigid>);
    static_assert(std::is_same_v<compose_result_t<Rigid, Similarity>, Similarity>);
    static_assert(std::is_same_v<compose_result_t<Rigid, VectorScale>, VectorScale>);
    static_assert(std::is_same_v<compose_result_t<Rigid, Affine>, Affine>);

    static_assert(std::is_same_v<compose_result_t<Similarity, Rigid>, Similarity>);
    static_assert(std::is_same_v<compose_result_t<Similarity, Similarity>, Similarity>);
    static_assert(std::is_same_v<compose_result_t<Similarity, VectorScale>, VectorScale>);
    static_assert(std::is_same_v<compose_result_t<Similarity, Affine>, Affine>);

    static_assert(std::is_same_v<compose_result_t<VectorScale, Rigid>, Affine>);
    static_assert(std::is_same_v<compose_result_t<VectorScale, Similarity>, Affine>);
    static_assert(std::is_same_v<compose_result_t<VectorScale, VectorScale>, Affine>);
    static_assert(std::is_same_v<compose_result_t<VectorScale, Affine>, Affine>);

    static_assert(std::is_same_v<compose_result_t<Affine, Rigid>, Affine>);
    static_assert(std::is_same_v<compose_result_t<Affine, Similarity>, Affine>);
    static_assert(std::is_same_v<compose_result_t<Affine, VectorScale>, Affine>);
    static_assert(std::is_same_v<compose_result_t<Affine, Affine>, Affine>);
}

TEST(TypedTransformTest, CompositionMatchesHomogeneousMatrixMultiplication) {
    const Rigid rigid = makeTransform<Rigid>(rotation(0.4), Vector(2.0, -1.0));
    const Similarity similarity = makeTransform<Similarity>(rotation(-0.2), 1.5, Vector(-3.0, 0.5));
    const VectorScale vector_scale = makeTransform<VectorScale>(rotation(0.7), Vector(2.0, 0.5), Vector(1.0, 4.0));
    const Affine affine = makeTransform<Affine>((Matrix() << 1.0, 0.3, 0.2, 1.4).finished(), Vector(-2.0, 3.0));

    const auto expect_composition = [](const auto &left, const auto &right) {
        EXPECT_TRUE(compose(left, right).matrix().isApprox(left.matrix() * right.matrix(), 1e-12));
    };

    expect_composition(rigid, rigid);
    expect_composition(rigid, similarity);
    expect_composition(similarity, vector_scale);
    expect_composition(vector_scale, rigid);
    expect_composition(vector_scale, vector_scale);
    expect_composition(affine, similarity);
}

TEST(TypedTransformTest, InverseMatchesDeclaredResultType) {
    const Rigid rigid = makeTransform<Rigid>(rotation(0.4), Vector(2.0, -1.0));
    const Similarity similarity = makeTransform<Similarity>(rotation(-0.2), 1.5, Vector(-3.0, 0.5));
    const VectorScale vector_scale = makeTransform<VectorScale>(rotation(0.7), Vector(2.0, 0.5), Vector(1.0, 4.0));
    const Affine affine = makeTransform<Affine>((Matrix() << 1.0, 0.3, 0.2, 1.4).finished(), Vector(-2.0, 3.0));

    static_assert(std::is_same_v<decltype(rigid.inverse()), Rigid>);
    static_assert(std::is_same_v<decltype(similarity.inverse()), Similarity>);
    static_assert(std::is_same_v<decltype(vector_scale.inverse()), Affine>);
    static_assert(std::is_same_v<decltype(affine.inverse()), Affine>);

    EXPECT_TRUE((rigid * rigid.inverse()).matrix().isApprox(Rigid{}.matrix(), 1e-12));
    EXPECT_TRUE((similarity * similarity.inverse()).matrix().isApprox(Rigid{}.matrix(), 1e-12));
    EXPECT_TRUE((vector_scale.toAffine() * vector_scale.inverse()).matrix().isApprox(Rigid{}.matrix(), 1e-12));
    EXPECT_TRUE((affine * affine.inverse()).matrix().isApprox(Rigid{}.matrix(), 1e-12));
}

TEST(TypedFrameGraphTest, RuntimeHierarchyPromotesWorldRelationship) {
    Node root{makeTransform<Rigid>(rotation(0.2), Vector(1.0, 2.0))};                               // NOLINT
    Node child{makeTransform<Similarity>(rotation(-0.1), 2.0, Vector(3.0, 0.0))};                   // NOLINT
    Node grandchild{makeTransform<VectorScale>(rotation(0.3), Vector(2.0, 0.5), Vector(0.0, 4.0))}; // NOLINT

    child.setParent(&root).unwrap();
    grandchild.setParent(&child).unwrap();

    EXPECT_TRUE(child.worldIs<Similarity>());
    EXPECT_TRUE(grandchild.worldIs<VectorScale>());

    child.setParentFromLocal( // NOLINTNEXTLINE
        makeTransform<VectorScale>(rotation(-0.1), Vector(3.0, 0.5), Vector(3.0, 0.0)));

    EXPECT_TRUE(child.worldIs<VectorScale>());
    EXPECT_TRUE(grandchild.worldIs<Affine>());
    EXPECT_TRUE(root.validateSubtree());
}

TEST(TypedFrameGraphTest, RuntimeReparentingRecomputesDescendants) {
    Node rigid_root{makeTransform<Rigid>(rotation(0.2), Vector(1.0, 2.0))}; // NOLINT
    Node affine_root(                                                       // NOLINTNEXTLINE
        makeTransform<Affine>((Matrix() << 1.0, 0.4, 0.0, 1.0).finished(), Vector(-2.0, 1.0)));
    Node child{makeTransform<Rigid>(rotation(-0.1), Vector(3.0, 0.0))};               // NOLINT
    Node grandchild{makeTransform<Similarity>(rotation(0.3), 2.0, Vector(0.0, 4.0))}; // NOLINT

    child.setParent(&rigid_root).unwrap();
    grandchild.setParent(&child).unwrap();
    EXPECT_TRUE(child.worldIs<Rigid>());
    EXPECT_TRUE(grandchild.worldIs<Similarity>());

    child.setParent(&affine_root).unwrap();
    EXPECT_TRUE(child.worldIs<Affine>());
    EXPECT_TRUE(grandchild.worldIs<Affine>());
    EXPECT_TRUE(rigid_root.validateSubtree());
    EXPECT_TRUE(affine_root.validateSubtree());
}

TEST(TypedFrameGraphTest, CoordinateTransformChangesRepresentationWithoutMovingPoint) {
    Node frame_a{makeTransform<Rigid>(rotation(0.5), Vector(2.0, 1.0))};             // NOLINT
    Node frame_b{makeTransform<Similarity>(rotation(-0.2), 1.5, Vector(-1.0, 3.0))}; // NOLINT

    const Vector point_b(4.0, -2.0);
    const Vector point_world = mapPoint(frame_b.worldFromLocal(), point_b);
    const Variant a_from_b = coordinateTransform(frame_a, frame_b);
    const Vector point_a = mapPoint(a_from_b, point_b);
    const Vector reconstructed_world = mapPoint(frame_a.worldFromLocal(), point_a);

    EXPECT_TRUE(reconstructed_world.isApprox(point_world, 1e-12));
}

TEST(TypedFrameGraphTest, RejectsCyclesAndMaintainsBidirectionalLinks) {
    Node root;
    Node child;
    Node grandchild;
    child.setParent(&root).unwrap();
    grandchild.setParent(&child).unwrap();

    const auto local_rigid = child.localAs<Rigid>();
    ASSERT_TRUE(local_rigid);
    EXPECT_EQ(&local_rigid.unwrap().get(), &std::get<Rigid>(child.parentFromLocal()));
    EXPECT_FALSE(child.localAs<Affine>());

    auto self_parent_result = root.setParent(&root);
    ASSERT_TRUE(self_parent_result.is_err());
    EXPECT_EQ(self_parent_result.unwrap_err(), FrameGraphError::SelfParent);

    auto cycle_result = root.setParent(&grandchild);
    ASSERT_TRUE(cycle_result.is_err());
    EXPECT_EQ(cycle_result.unwrap_err(), FrameGraphError::CycleDetected);
    EXPECT_TRUE(root.validateSubtree());

    grandchild.setParent(&root).unwrap();
    EXPECT_EQ(child.children().size(), 0);
    EXPECT_EQ(root.children().size(), 2);
    EXPECT_TRUE(root.validateSubtree());
}

// NOLINTEND(readability-identifier-length, readability-magic-numbers)

} // namespace

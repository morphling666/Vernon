#include "utils/typed_transform.hpp"

#include <Eigen/Geometry>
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
    EXPECT_EQ(Rot::from(reflection).unwrap_err(), TransformError::InvalidRotation);
    EXPECT_EQ(Similarity::from(Rot{}, 0.0).unwrap_err(), TransformError::NonPositiveScale);
    EXPECT_EQ(Similarity::from(Rot{}, -1.0).unwrap_err(), TransformError::NonPositiveScale);
    EXPECT_EQ(VectorScale::from(Rot{}, Vector(1.0, NAN)).unwrap_err(), TransformError::NonFiniteScale);
    EXPECT_EQ(Affine::from((Matrix() << 1.0, NAN, 0.0, 1.0).finished()).unwrap_err(), TransformError::NonFiniteLinear);
    // A zero scale has no inverse, so it is no affine map.
    EXPECT_EQ(VectorScale::from(Rot{}, Vector(0.0, 2.0)).unwrap_err(), TransformError::ZeroScale);
    EXPECT_EQ(VectorScale::from(Rot{}, Vector(1e-300, 2.0)).unwrap_err(), TransformError::ZeroScale);
    EXPECT_EQ(Affine::from((Matrix() << 1.0, 2.0, 2.0, 4.0).finished()).unwrap_err(), TransformError::SingularLinear);
    EXPECT_TRUE(VectorScale::from(Rot{}, Vector(1e-300, 1e-300)));
}

TEST(TypedTransformTest, NearestRotationDropsRoundingAndScale) {
    const Matrix rounded = rotation(0.7).matrix().cast<float>().cast<T>();
    ASSERT_FALSE(Rot::from(rounded));
    EXPECT_TRUE(Rot::nearest(rounded).unwrap().matrix().isApprox(rotation(0.7).matrix(), 1e-6));
    EXPECT_TRUE(Rot::nearest(rotation(0.7).matrix() * Vector(2.0, 0.5).asDiagonal())
                    .unwrap()
                    .matrix()
                    .isApprox(rotation(0.7).matrix(), 1e-12));
    Matrix reflection = Matrix::Identity();
    reflection(0, 0) = -1;
    EXPECT_EQ(Rot::nearest(reflection).unwrap_err(), TransformError::InvalidRotation);
    EXPECT_EQ(Rot::nearest(Matrix::Zero()).unwrap_err(), TransformError::InvalidRotation);
}

TEST(TypedTransformTest, MirrorsKeepTheirMapWithCanonicalSigns) {
    const VectorScale mirrored = makeTransform<VectorScale>(rotation(0.4), Vector(2.0, -3.0), Vector(1.0, 0.0));
    EXPECT_TRUE(mirrored.validate());
    EXPECT_EQ(mirrored.scale(), Vector(-2.0, 3.0));
    EXPECT_TRUE(mirrored.linear().isApprox(rotation(0.4).matrix() * Vector(2.0, -3.0).asDiagonal(), 1e-12));
    EXPECT_LT(mirrored.linear().determinant(), 0.0);
    // Two mirrors are a rotation.
    EXPECT_EQ(makeTransform<VectorScale>(rotation(0.4), Vector(-2.0, -3.0)).scale(), Vector(2.0, 3.0));

    using Vector3 = Eigen::Vector3d;
    const Rotation<T, 3> about =
        makeTransform<Rotation<T, 3>>((Eigen::Matrix3d() << 0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0).finished());
    const auto spatial = makeTransform<VectorScaleTransform<T, 3>>(about, Vector3(-1.0, -2.0, -3.0));
    EXPECT_EQ(spatial.scale(), Vector3(-1.0, 2.0, 3.0));
    EXPECT_TRUE(spatial.linear().isApprox(about.matrix() * Vector3(-1.0, -2.0, -3.0).asDiagonal(), 1e-12));
    EXPECT_TRUE(spatial.validate());

    const Affine reflection = makeTransform<Affine>((Matrix() << -1.0, 0.0, 0.0, 1.0).finished(), Vector(2.0, 0.0));
    EXPECT_TRUE((reflection * reflection.inverse()).matrix().isApprox(Rigid{}.matrix(), 1e-12));
    EXPECT_TRUE((mirrored.toAffine() * mirrored.inverse()).matrix().isApprox(Rigid{}.matrix(), 1e-12));
}

TEST(TypedTransformTest, NearestVectorScaleReadsTheChannelsOfAnyKind) {
    const VectorScale mirrored = makeTransform<VectorScale>(rotation(0.4), Vector(2.0, -3.0), Vector(1.0, 5.0));
    const TransformVariant<T, dimension> as_affine = mirrored.toAffine();
    const VectorScale read = nearestVectorScale(as_affine).unwrap();
    EXPECT_TRUE(read.rotation().matrix().isApprox(mirrored.rotation().matrix(), 1e-12));
    EXPECT_TRUE(read.scale().isApprox(mirrored.scale(), 1e-12)) << read.scale();
    EXPECT_EQ(read.translation(), mirrored.translation());

    const TransformVariant<T, dimension> rigid = makeTransform<Rigid>(rotation(-0.3), Vector(2.0, 0.0));
    EXPECT_TRUE(nearestVectorScale(rigid).unwrap().matrix().isApprox(matrix(rigid), 1e-12));
    // A shear keeps the rotation nearest it and the scales it has along that rotation's axes.
    const TransformVariant<T, dimension> sheared = makeTransform<Affine>((Matrix() << 1.0, 0.5, 0.0, 1.0).finished());
    const VectorScale unsheared = nearestVectorScale(sheared).unwrap();
    const Matrix polar = Rot::nearest((Matrix() << 1.0, 0.5, 0.0, 1.0).finished()).unwrap().matrix();
    EXPECT_TRUE(unsheared.rotation().matrix().isApprox(polar, 1e-12));
    EXPECT_TRUE(unsheared.scale().isApprox((polar.transpose() * (Matrix() << 1.0, 0.5, 0.0, 1.0).finished()).diagonal(),
                                           1e-12));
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

TEST(TypedTransformTest, RadiansScaleDegreesByPiOver180) {
    EXPECT_DOUBLE_EQ(radians(180.0), EIGEN_PI);
    EXPECT_DOUBLE_EQ(radians(90.0), EIGEN_PI / 2.0);
    EXPECT_DOUBLE_EQ(radians(-45.0), -EIGEN_PI / 4.0);
    EXPECT_FLOAT_EQ(radians(30.0F), static_cast<float>(EIGEN_PI) / 6.0F);
}

TEST(TypedTransformTest, RollPitchYawTurnsAboutFixedXThenYThenZ) {
    using Rot3 = Rotation<T, 3>;
    for (const Eigen::Vector3d &rpy : {Eigen::Vector3d(0.3, -0.7, 1.9), Eigen::Vector3d(-2.5, 1.2, -0.4),
                                       Eigen::Vector3d(EIGEN_PI / 2.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 0.0)}) {
        const Eigen::Matrix3d expected = (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
                                          Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
                                          Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX()))
                                             .toRotationMatrix();
        auto turned = Rot3::fromRollPitchYaw(rpy);
        ASSERT_TRUE(turned) << rpy.transpose();
        EXPECT_TRUE(turned.unwrap().matrix().isApprox(expected, 1e-12)) << rpy.transpose();
    }
    // A quarter yaw takes +x to +y; a quarter pitch takes +z to +x; a quarter roll takes +y to +z.
    EXPECT_TRUE((Rot3::fromRollPitchYaw({0.0, 0.0, EIGEN_PI / 2.0}).unwrap().matrix() * Eigen::Vector3d::UnitX())
                    .isApprox(Eigen::Vector3d::UnitY(), 1e-12));
    EXPECT_TRUE((Rot3::fromRollPitchYaw({0.0, EIGEN_PI / 2.0, 0.0}).unwrap().matrix() * Eigen::Vector3d::UnitZ())
                    .isApprox(Eigen::Vector3d::UnitX(), 1e-12));
    EXPECT_TRUE((Rot3::fromRollPitchYaw({EIGEN_PI / 2.0, 0.0, 0.0}).unwrap().matrix() * Eigen::Vector3d::UnitY())
                    .isApprox(Eigen::Vector3d::UnitZ(), 1e-12));
    for (const Eigen::Vector3d &rpy : {Eigen::Vector3d(0.0, NAN, 0.0), Eigen::Vector3d(INFINITY, 0.0, 0.0)}) {
        EXPECT_EQ(Rot3::fromRollPitchYaw(rpy).unwrap_err(), TransformError::InvalidRotation) << rpy.transpose();
    }
}

// NOLINTEND(readability-identifier-length, readability-magic-numbers)

} // namespace

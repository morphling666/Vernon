#include "geometry/common/sdf_shape.h"
#include "geometry/surface_mesh/shapes.h"
#include "mesh_fixtures.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <random>

using namespace vernon;
using namespace vernon::geometry;

namespace {

bool holds(const std::vector<Eigen::Vector3d> &points, const Eigen::Vector3d &point) {
    return std::any_of(points.begin(), points.end(),
                       [&](const Eigen::Vector3d &p) { return (p - point).norm() < 1e-12; });
}

} // namespace

TEST(SdfShapeTest, ABoxShapeKeepsItsCornersAndSpacesItsPoints) {
    const SdfShape shape = SdfShape::cook(boxMesh(Eigen::Vector3f(1.0F, 0.6F, 0.4F)), 16).expect("the box's shape");
    const auto valid = shape.validate();
    ASSERT_TRUE(valid.is_ok()) << valid.unwrap_err();
    EXPECT_DOUBLE_EQ(shape.spacing(), 2.0 * shape.field().h());
    EXPECT_TRUE(shape.extent().isApprox(Eigen::Vector3d(0.5, 0.3, 0.2), 1e-7));
    for (u32 corner = 0; corner < 8; ++corner) {
        const Eigen::Vector3d at((corner & 1U) != 0 ? 0.5 : -0.5, (corner & 2U) != 0 ? 0.3 : -0.3,
                                 (corner & 4U) != 0 ? 0.2 : -0.2);
        EXPECT_TRUE(holds(shape.points(), at.cast<f32>().cast<f64>())) << at.transpose();
    }
    // Each cube of side `spacing` holds one point unless it holds a corner, so the points cover the 2.48 m^2 of
    // surface at about one per spacing^2.
    const f64 per_point = 2.48 / static_cast<f64>(shape.points().size());
    const f64 cube = shape.spacing() * shape.spacing();
    EXPECT_GT(per_point, 0.2 * cube);
    EXPECT_LT(per_point, 1.5 * cube);
    EXPECT_EQ(shape.chunks().size(), (shape.points().size() + SdfShape::point_chunk - 1) / SdfShape::point_chunk);
}

TEST(SdfShapeTest, TheZOrderPacksAChunkFarTighterThanARandomOrder) {
    const SdfShape shape = SdfShape::cook(torusMesh(0.3F, 0.5F, 32, 16), 32).expect("the torus's shape");
    ASSERT_TRUE(shape.validate().is_ok());
    const auto median = [](std::vector<f64> values) {
        std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2), values.end());
        return values[values.size() / 2];
    };
    std::vector<f64> radii;
    for (const SdfShape::Chunk &chunk : shape.chunks()) {
        radii.push_back(chunk.radius);
    }
    std::vector<Eigen::Vector3d> shuffled = shape.points();
    std::shuffle(shuffled.begin(), shuffled.end(), std::mt19937(8));
    std::vector<f64> spreads;
    for (usize start = 0; start + SdfShape::point_chunk <= shuffled.size(); start += SdfShape::point_chunk) {
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (usize at = start; at < start + SdfShape::point_chunk; ++at) {
            mean += shuffled[at] / static_cast<f64>(SdfShape::point_chunk);
        }
        f64 spread = 0.0;
        for (usize at = start; at < start + SdfShape::point_chunk; ++at) {
            spread = std::max(spread, (shuffled[at] - mean).norm());
        }
        spreads.push_back(spread);
    }
    EXPECT_LT(median(radii), median(spreads) / 2);
}

TEST(SdfShapeTest, PartsRebuildTheSameShapeAndCopiesShare) {
    const SurfaceMesh capsule = fixtures::loadTestObj("capsule/capsule.obj");
    const SdfShape shape = SdfShape::cook(capsule, 16).expect("the capsule's shape");
    const SparseSdf &field = shape.field();
    const SdfShape rebuilt =
        SdfShape::fromParts(shape.mesh(),
                            SparseSdf::fromParts(field.low(), field.h(), field.bricks(), field.band(), field.coarse(),
                                                 field.index(), field.samples())
                                .expect("the field's parts"),
                            shape.spacing())
            .expect("the shape's parts");
    EXPECT_EQ(rebuilt.points(), shape.points());
    EXPECT_EQ(rebuilt.extent(), shape.extent());
    const SdfShape copy = shape;
    EXPECT_EQ(&copy.points(), &shape.points());
}

TEST(SdfShapeTest, AFieldOfAnotherMeshOrNoSpacingMakesNoShape) {
    const SdfShape box = SdfShape::cook(boxMesh(), 16).expect("the box's shape");
    const SdfShape small = SdfShape::cook(boxMesh(Eigen::Vector3f::Constant(0.2F)), 16).expect("the small box");
    EXPECT_TRUE(SdfShape::fromParts(box.mesh(), small.field(), box.spacing()).is_err());
    EXPECT_TRUE(SdfShape::fromParts(box.mesh(), box.field(), 0.0).is_err());
    EXPECT_TRUE(SdfShape::cook(boxMesh(), 16, none, -1.0).is_err());
}

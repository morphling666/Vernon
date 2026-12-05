#include "geometry/algorithm/convex_decompose.h"
#include "geometry/surface_mesh/shapes.h"

#include <gtest/gtest.h>

#include <algorithm>
using namespace vernon;
using namespace vernon::geometry;

namespace {

SurfaceMesh polygons(std::vector<Eigen::Vector3f> positions, const std::vector<std::vector<u32>> &faces) {
    std::vector<u32> sizes;
    std::vector<PointIndex> corners;
    for (const std::vector<u32> &face : faces) {
        sizes.push_back(static_cast<u32>(face.size()));
        for (const u32 point : face) {
            corners.push_back(PointIndex(point));
        }
    }
    return SurfaceMesh::fromPolygons(std::move(positions), sizes, std::move(corners)).expect("the faces are valid");
}

/// An L-shaped prism: the square [0, 2]^2 without its quarter [1, 2]^2, 1 high. It fills 3 of its hull's 3.5.
SurfaceMesh ell() {
    std::vector<Eigen::Vector3f> positions;
    for (const f32 z : {0.0F, 1.0F}) {
        for (const auto &[x, y] : std::vector<std::pair<f32, f32>>{
                 {0.0F, 0.0F}, {2.0F, 0.0F}, {2.0F, 1.0F}, {1.0F, 1.0F}, {1.0F, 2.0F}, {0.0F, 2.0F}}) {
            positions.emplace_back(x, y, z);
        }
    }
    std::vector<std::vector<u32>> faces{{0, 5, 4, 3, 2, 1}, {6, 7, 8, 9, 10, 11}};
    for (u32 i = 0; i < 6; ++i) {
        const u32 next = (i + 1) % 6;
        faces.push_back({i, next, next + 6, i + 6});
    }
    return polygons(std::move(positions), faces);
}

bool covered(const ConvexPieces &pieces, const Eigen::Vector3f &point) {
    return std::any_of(pieces.hulls.begin(), pieces.hulls.end(),
                       [&](const ConvexHullf &hull) { return hull.contain(point, 0.0F); });
}

TEST(ConvexDecomposeTest, AConvexMeshIsItsHull) {
    for (const SurfaceMesh &mesh : {boxMesh(), sphereMesh(2.0F)}) {
        auto pieces = convexDecompose(mesh);
        ASSERT_TRUE(pieces) << pieces.unwrap_err();
        ASSERT_EQ(pieces.unwrap().hulls.size(), 1U);
        EXPECT_FALSE(pieces.unwrap().thickened);
        const ConvexHullf &hull = pieces.unwrap().hulls[0];
        EXPECT_TRUE(hull.validate());
        const AxisAlignedBound3f bound(mesh.positions().begin(), mesh.positions().end());
        EXPECT_TRUE(hull.aabb().minVertex().isApprox(bound.minVertex()));
        EXPECT_TRUE(hull.aabb().maxVertex().isApprox(bound.maxVertex()));
    }
}

TEST(ConvexDecomposeTest, AConcaveMeshSplitsAroundItsNotch) {
    auto pieces = convexDecompose(ell());
    ASSERT_TRUE(pieces) << pieces.unwrap_err();
    ASSERT_GE(pieces.unwrap().hulls.size(), 2U);
    EXPECT_LE(pieces.unwrap().hulls.size(), ConvexDecomposition{}.max_pieces);
    for (const ConvexHullf &hull : pieces.unwrap().hulls) {
        auto valid = hull.validate();
        EXPECT_TRUE(valid) << valid.unwrap_err();
    }
    EXPECT_TRUE(covered(pieces.unwrap(), Eigen::Vector3f(0.5F, 0.5F, 0.5F)));
    EXPECT_TRUE(covered(pieces.unwrap(), Eigen::Vector3f(1.5F, 0.5F, 0.5F)));
    EXPECT_TRUE(covered(pieces.unwrap(), Eigen::Vector3f(0.5F, 1.5F, 0.5F)));
    EXPECT_FALSE(covered(pieces.unwrap(), Eigen::Vector3f(1.5F, 1.5F, 0.5F))) << "the notch is filled";

    // a tolerance above the notch's share of the hull keeps the hull whole
    ConvexDecomposition loose;
    loose.max_volume_error = 0.2;
    auto whole = convexDecompose(ell(), loose);
    ASSERT_TRUE(whole) << whole.unwrap_err();
    EXPECT_EQ(whole.unwrap().hulls.size(), 1U);
}

TEST(ConvexDecomposeTest, AnOpenMeshIsItsHull) {
    // the L without its top: it encloses no volume to compare with its hull's
    SurfaceMesh open = ell();
    std::vector<std::vector<u32>> faces{{0, 5, 4, 3, 2, 1}};
    for (u32 i = 0; i < 6; ++i) {
        const u32 next = (i + 1) % 6;
        faces.push_back({i, next, next + 6, i + 6});
    }
    auto pieces = convexDecompose(polygons(open.positions(), faces));
    ASSERT_TRUE(pieces) << pieces.unwrap_err();
    EXPECT_EQ(pieces.unwrap().hulls.size(), 1U);
}

TEST(ConvexDecomposeTest, AFlatMeshIsThickenedOnlyWhenAsked) {
    const SurfaceMesh square =
        polygons({{0.0F, 0.0F, 0.0F}, {1.0F, 0.0F, 0.0F}, {1.0F, 1.0F, 0.0F}, {0.0F, 1.0F, 0.0F}},
                 std::vector<std::vector<u32>>{{0, 1, 2, 3}});
    auto flat = convexDecompose(square);
    ASSERT_FALSE(flat);
    EXPECT_NE(flat.unwrap_err().find("bounds no volume"), std::string::npos) << flat.unwrap_err();

    ConvexDecomposition options;
    options.min_thickness = 0.01;
    auto thick = convexDecompose(square, options);
    ASSERT_TRUE(thick) << thick.unwrap_err();
    ASSERT_EQ(thick.unwrap().hulls.size(), 1U);
    ASSERT_TRUE(thick.unwrap().thickened);
    EXPECT_EQ(*thick.unwrap().thickened, 0.01);
    const Eigen::Vector3f size = thick.unwrap().hulls[0].aabb().sizes();
    EXPECT_NEAR(size.z(), 0.01F, 1e-5F);
    EXPECT_NEAR(size.x(), 1.0F, 1e-5F);

    // a solid hull is never thickened, however thin
    auto thin = convexDecompose(boxMesh(), options);
    ASSERT_TRUE(thin) << thin.unwrap_err();
    EXPECT_FALSE(thin.unwrap().thickened);
}

TEST(ConvexDecomposeTest, RejectsTooFewPointsAndOptionsOutOfRange) {
    EXPECT_FALSE(convexDecompose(SurfaceMesh{}));
    for (const auto &change : std::vector<void (*)(ConvexDecomposition &)>{
             [](ConvexDecomposition &options) { options.voxels = 10; },
             [](ConvexDecomposition &options) { options.max_pieces = 0; },
             [](ConvexDecomposition &options) { options.max_piece_points = 4; },
             [](ConvexDecomposition &options) { options.max_volume_error = 1.0; },
             [](ConvexDecomposition &options) { options.min_thickness = -1.0; }}) {
        ConvexDecomposition options;
        change(options);
        auto pieces = convexDecompose(boxMesh(), options);
        ASSERT_FALSE(pieces);
        EXPECT_NE(pieces.unwrap_err().find("out of range"), std::string::npos) << pieces.unwrap_err();
    }
}

} // namespace

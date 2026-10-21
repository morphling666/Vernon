#include "geometry/algorithm/convex_decompose.h"
#include "geometry/surface_mesh/shapes.h"

#include <Eigen/Geometry>
#include <gtest/gtest.h>
using namespace vernon;
using namespace vernon::geometry;

namespace {

Eigen::AlignedBox3f bounds(const SurfaceMesh &mesh) {
    Eigen::AlignedBox3f box;
    for (const Eigen::Vector3f &position : mesh.positions()) {
        box.extend(position);
    }
    return box;
}

TEST(ConvexDecomposeTest, ClosedHullsSpanTheMesh) {
    const ConvexDecomposition decomposition(ConvexDecomposition::Parameters{});
    for (const SurfaceMesh &mesh : {boxMesh(), sphereMesh(2.0F)}) {
        auto hulls = decomposition.decompose(mesh);
        ASSERT_TRUE(hulls) << hulls.unwrap_err();
        Eigen::AlignedBox3f covered;
        for (SurfaceMesh &hull : hulls.unwrap()) {
            auto valid = hull.validate();
            EXPECT_TRUE(valid) << valid.unwrap_err();
            EXPECT_TRUE(hull.buildRadialEdgeAdjacency().isManifold());
            covered.extend(bounds(hull));
        }
        const Eigen::AlignedBox3f expected = bounds(mesh);
        const f32 tolerance = 0.05F * expected.diagonal().norm();
        EXPECT_LT((covered.min() - expected.min()).cwiseAbs().maxCoeff(), tolerance);
        EXPECT_LT((covered.max() - expected.max()).cwiseAbs().maxCoeff(), tolerance);
    }
}

TEST(ConvexDecomposeTest, RejectsAMeshWithoutFaces) {
    const ConvexDecomposition decomposition(ConvexDecomposition::Parameters{});
    EXPECT_FALSE(decomposition.decompose(SurfaceMesh{}));
}

} // namespace

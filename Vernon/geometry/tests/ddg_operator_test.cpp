#include "geometry/ddg/operator.h"
#include "mesh_fixtures.h"
#include <gtest/gtest.h>

using namespace vernon;
using namespace vernon::geometry;

namespace {

SurfaceMesh createTetrahedron() {
    fixtures::Polygons polygons;
    polygons.positions = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (const std::vector<u32> &face : std::vector<std::vector<u32>>{{0, 2, 1}, {0, 1, 3}, {1, 2, 3}, {0, 3, 2}}) {
        polygons.addFace(face);
    }
    return std::move(polygons).build();
}

} // namespace

TEST(DifferentialOperatorTest, BoundaryOfBoundaryIsZero) {
    SurfaceMesh mesh = createTetrahedron();
    DifferentialOperator op = DifferentialOperator::build(mesh).expect("triangle mesh");

    EXPECT_EQ(op.d0().rows(), 6);
    EXPECT_EQ(op.d0().cols(), 4);
    EXPECT_EQ(op.d1().rows(), 4);
    EXPECT_EQ(op.d1().cols(), 6);
    Eigen::MatrixXd dd = Eigen::MatrixXd(op.d1() * op.d0());
    EXPECT_EQ(dd.cwiseAbs().maxCoeff(), 0.0);
}

TEST(DifferentialOperatorTest, HodgeStarsMeasureTheRightTriangle) {
    // Right isoceles triangle with legs 0-1 and 0-2: area 1/2, right angle at point 0, 45 degrees elsewhere.
    fixtures::Polygons polygons;
    polygons.positions = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
    polygons.addFace({0, 1, 2});
    SurfaceMesh mesh = std::move(polygons).build();
    DifferentialOperator op = DifferentialOperator::build(mesh).expect("triangle mesh");

    EXPECT_DOUBLE_EQ(op.h2().coeff(0, 0), 2.0);
    for (int point = 0; point < 3; ++point) {
        EXPECT_DOUBLE_EQ(op.h0().coeff(point, point), 1.0 / 6.0);
    }
    const RadialEdgeAdjacency adjacency = mesh.buildRadialEdgeAdjacency();
    const EdgeIndex hypotenuse = adjacency.findEdge(PointIndex(1), PointIndex(2)).unwrap();
    const EdgeIndex leg = adjacency.findEdge(PointIndex(0), PointIndex(1)).unwrap();
    // cot 90 = 0 opposite the hypotenuse, cot 45 = 1 opposite each leg, halved for the single face.
    EXPECT_NEAR(op.h1().coeff(hypotenuse.value, hypotenuse.value), 0.0, 1e-12);
    EXPECT_NEAR(op.h1().coeff(leg.value, leg.value), 0.5, 1e-7);
}

TEST(DifferentialOperatorTest, CotanLaplacianIsSymmetricWithZeroRowSums) {
    SurfaceMesh mesh = createTetrahedron();
    DifferentialOperator op = DifferentialOperator::build(mesh).expect("triangle mesh");

    Eigen::MatrixXd laplacian = Eigen::MatrixXd(op.d0().transpose() * op.h1() * op.d0());
    EXPECT_TRUE(laplacian.isApprox(laplacian.transpose()));
    EXPECT_LT(laplacian.rowwise().sum().cwiseAbs().maxCoeff(), 1e-12);
    // The dual areas partition the surface.
    EXPECT_NEAR(op.h0().diagonal().sum(), 1.5 + std::sqrt(3.0) / 2.0, 1e-6);
}

TEST(DifferentialOperatorTest, RejectsNonTriangles) {
    fixtures::Polygons polygons;
    polygons.positions = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}};
    polygons.addFace({0, 1, 3, 2});

    EXPECT_FALSE(DifferentialOperator::build(std::move(polygons).build()));
}

TEST(DifferentialOperatorTest, IndexesTheMeshLeftByARemoval) {
    SurfaceMesh mesh = createTetrahedron();
    mesh.removePoint(PointIndex(3)).expect("existing point");

    DifferentialOperator op = DifferentialOperator::build(mesh).expect("triangle mesh");

    EXPECT_EQ(op.d0().rows(), 3);
    EXPECT_EQ(op.d0().cols(), 3);
    EXPECT_EQ(op.d1().rows(), 1);
}

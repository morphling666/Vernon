#include "geometry/algorithm/simulation_generators.h"
#include "geometry/algorithm/tetrahedralize.h"

#include <gtest/gtest.h>

#include <cmath>

namespace vernon::geometry {
namespace {

f64 totalVolume(const TetMesh &mesh) {
    f64 volume = 0.0;
    for (u32 t = 0; t < mesh.tetCount(); ++t) {
        volume += mesh.volume(t);
    }
    return volume;
}

/// The closed surface of the axis-aligned box from `low` to `high`, wound outward.
std::pair<std::vector<Eigen::Vector3d>, std::vector<std::array<u32, 3>>> boxSurface(const Eigen::Vector3d &low,
                                                                                    const Eigen::Vector3d &high) {
    std::vector<Eigen::Vector3d> points;
    for (u32 c = 0; c < 8; ++c) {
        points.emplace_back((c & 1U) != 0 ? high.x() : low.x(), (c & 2U) != 0 ? high.y() : low.y(),
                            (c & 4U) != 0 ? high.z() : low.z());
    }
    std::vector<std::array<u32, 3>> triangles = {{0, 2, 3}, {0, 3, 1}, {4, 5, 7}, {4, 7, 6}, {0, 1, 5}, {0, 5, 4},
                                                 {2, 6, 7}, {2, 7, 3}, {0, 4, 6}, {0, 6, 2}, {1, 3, 7}, {1, 7, 5}};
    return {points, triangles};
}

TEST(SimulationGeneratorsTest, GridSheetsWindUpAlongTheirAxesAndSpanTheirUvsPerStrip) {
    SheetGrid grid;
    grid.size = Eigen::Vector2d(0.62, 0.4);
    grid.cells = {4, 2};
    grid.origin = Eigen::Vector3d(-0.31, 0.0, 0.05);
    grid.axes = {0, 2};
    grid.strips = 2;
    grid.gap = 0.02;
    const UvSurface sheet = gridSheet(grid).unwrap();
    ASSERT_EQ(sheet.positions.size(), 2U * 3U * 3U);
    ASSERT_EQ(sheet.triangles.size(), 2U * 2U * 2U * 2U);
    const f64 width = (0.62 - 0.02) / 2.0;
    EXPECT_NEAR(sheet.positions[2].x(), -0.31 + width, 1e-15);
    EXPECT_NEAR(sheet.positions[9].x(), -0.31 + width + 0.02, 1e-15);
    EXPECT_EQ(sheet.positions.back().z(), 0.05 + 0.4);
    // x then z spans the sheet, so its triangles wind counterclockwise seen from -y.
    for (const std::array<u32, 3> &t : sheet.triangles) {
        const Eigen::Vector3d n =
            (sheet.positions[t[1]] - sheet.positions[t[0]]).cross(sheet.positions[t[2]] - sheet.positions[t[0]]);
        EXPECT_LT(n.y(), 0.0);
        EXPECT_EQ(t[0] / 9, t[2] / 9) << "a triangle joins two strips";
    }
    for (usize first : {usize{0}, usize{9}}) {
        EXPECT_EQ(sheet.uvs[first], Eigen::Vector2d(0.0, 0.0));
        EXPECT_EQ(sheet.uvs[first + 8], Eigen::Vector2d(1.0, 1.0));
    }
    grid.cells = {5, 2};
    EXPECT_FALSE(gridSheet(grid)) << "five cells do not split into two strips";
}

TEST(SimulationGeneratorsTest, KuhnBoxesFillTheirBoxWithConformingPositiveTets) {
    const TetMesh box = boxTets(Eigen::Vector3d(0.2, 0.3, 0.4), {2, 3, 1}, Eigen::Vector3d(1.0, 0.0, -1.0)).unwrap();
    EXPECT_EQ(box.pointCount(), 3U * 4U * 2U);
    EXPECT_EQ(box.tetCount(), 6U * 6U);
    EXPECT_NEAR(totalVolume(box), 0.2 * 0.3 * 0.4, 1e-15);
    EXPECT_TRUE(box.positions().back().isApprox(Eigen::Vector3d(1.2, 0.3, -0.6), 1e-15));
    EXPECT_TRUE(box.validate());
    EXPECT_FALSE(boxTets(Eigen::Vector3d::Ones(), {1, 0, 1}, Eigen::Vector3d::Zero()));
}

TEST(SimulationGeneratorsTest, LinesEndExactlyAtTheirEnds) {
    const Polyline line = linePolyline(Eigen::Vector3d::Zero(), Eigen::Vector3d(0.8, 0.0, 0.0), 32).unwrap();
    ASSERT_EQ(line.pointCount(), 33U);
    EXPECT_EQ(line.positions().back(), Eigen::Vector3d(0.8, 0.0, 0.0));
    EXPECT_EQ(line.offsets(), (std::vector<u32>{0, 33}));
    EXPECT_FALSE(linePolyline(Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(), 0));
}

TEST(TetrahedralizeTest, BccLatticesSpanOctahedraBetweenFaceAdjacentCenters) {
    const f64 h = 0.5;
    // A 1-cell span pads to 3 cells each way: 3 * 3 * 2 adjacent center pairs per axis, four tets each.
    const TetSoup soup = bccLattice(Eigen::Vector3d::Zero(), Eigen::Vector3d::Constant(0.5), h);
    EXPECT_EQ(soup.positions.size(), (4U * 4U * 4U) + (3U * 3U * 3U));
    ASSERT_EQ(soup.tets.size(), 3U * 18U * 4U);
    const TetMesh mesh = TetMesh::create(soup.positions, soup.tets).unwrap();
    for (u32 t = 0; t < mesh.tetCount(); ++t) {
        EXPECT_NEAR(mesh.volume(t), h * h * h / 12.0, 1e-15);
    }
}

TEST(TetrahedralizeTest, WindingNumbersTellInsideFromOutsideAClosedSurface) {
    const auto [points, triangles] = boxSurface(Eigen::Vector3d::Zero(), Eigen::Vector3d::Ones());
    const std::vector<f64> winding = windingNumbers({Eigen::Vector3d::Constant(0.5), Eigen::Vector3d(0.9, 0.1, 0.2),
                                                     Eigen::Vector3d(1.5, 0.5, 0.5), Eigen::Vector3d(-3.0, 2.0, 0.1)},
                                                    points, triangles);
    EXPECT_NEAR(winding[0], 1.0, 1e-12);
    EXPECT_NEAR(winding[1], 1.0, 1e-12);
    EXPECT_NEAR(winding[2], 0.0, 1e-12);
    EXPECT_NEAR(winding[3], 0.0, 1e-12);
}

TEST(TetrahedralizeTest, CarvedLatticesCoverTheSurfaceAndHoldEveryAnchor) {
    const auto [points, triangles] = boxSurface(Eigen::Vector3d::Zero(), Eigen::Vector3d(1.0, 0.6, 0.4));
    const std::vector<Eigen::Vector3d> anchors = {Eigen::Vector3d(1.0, 0.6, 0.4), Eigen::Vector3d(0.5, 0.3, 0.0)};
    const TetMesh mesh = tetrahedralize(points, triangles, 0.2, anchors).unwrap();
    EXPECT_TRUE(mesh.validate());
    EXPECT_GE(totalVolume(mesh), 1.0 * 0.6 * 0.4);
    for (const Eigen::Vector3d &anchor : anchors) {
        EXPECT_TRUE(mesh.locate(anchor)) << anchor.transpose();
    }
    for (const Eigen::Vector3d &corner : points) {
        EXPECT_TRUE(mesh.locate(corner)) << corner.transpose();
    }
    EXPECT_FALSE(tetrahedralize(points, triangles, 0.0, {}));
}

TEST(TetrahedralizeTest, EnclosingTetsMaximizeTheLeastWeight) {
    const TetMesh box = boxTets(Eigen::Vector3d::Ones(), {1, 1, 1}, Eigen::Vector3d::Zero()).unwrap();
    const Eigen::Vector3d inside(0.6, 0.3, 0.2);
    const TetLocation at = box.enclosing(inside);
    EXPECT_GE(at.weights.minCoeff(), 0.0);
    EXPECT_EQ(at.tet, box.locate(inside)->tet);
    const TetLocation outside = box.enclosing(Eigen::Vector3d(2.0, 0.5, 0.5));
    for (u32 t = 0; t < box.tetCount(); ++t) {
        EXPECT_LE(box.weights(t, Eigen::Vector3d(2.0, 0.5, 0.5)).minCoeff(), outside.weights.minCoeff());
    }
}

} // namespace
} // namespace vernon::geometry

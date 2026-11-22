#include "physics/deformable_derivation.h"

#include "geometry/algorithm/simulation_generators.h"

#include <gtest/gtest.h>

#include <cmath>
#include <numeric>
#include <set>

namespace vernon::physics {
namespace {

geometry::UvSurface flatSheet(u32 nx, u32 ny) {
    geometry::SheetGrid grid;
    grid.size = Eigen::Vector2d(0.6, 0.4);
    grid.cells = {nx, ny};
    return geometry::gridSheet(grid).unwrap();
}

Eigen::Vector3d ringNormal(const geometry::UvSurface &render, const geometry::MeshEmbedding &embedding, usize v) {
    const Eigen::Vector4i &r = embedding.rings[v];
    return (render.positions[r[0]] - render.positions[r[2]]).cross(render.positions[r[1]] - render.positions[r[3]]);
}

/// Where the embedding puts point `v` with the particles at rest; an offset turns by no rotation there.
Eigen::Vector3d placed(const geometry::MeshEmbedding &embedding, const std::vector<Eigen::Vector3d> &particles,
                       usize v) {
    Eigen::Vector3d point = embedding.offsets[v].cast<f64>();
    for (Eigen::Index k = 0; k < 4; ++k) {
        point += static_cast<f64>(embedding.weights[v][k]) * particles[embedding.corners[v][k]];
    }
    return point;
}

TEST(DeformableDerivationTest, ClothHingesEveryInteriorEdgeFromTheFaceWindingItUpward) {
    const geometry::UvSurface sheet = flatSheet(4, 3);
    const DeformableDerivation d = deriveCloth(sheet.positions, sheet.triangles).unwrap();
    // A grid's interior edges: (nx - 1) ny vertical, nx (ny - 1) horizontal and one diagonal per quad.
    EXPECT_EQ(d.hinges.size(), (3U * 3U) + (4U * 2U) + (4U * 3U));
    for (usize h = 0; h < d.hinges.size(); ++h) {
        const std::array<u32, 4> &hinge = d.hinges[h];
        EXPECT_LT(hinge[0], hinge[1]);
        const std::array<u32, 3> &face0 = d.triangles[d.hinge_faces[h][0]];
        const std::array<u32, 3> &face1 = d.triangles[d.hinge_faces[h][1]];
        EXPECT_TRUE(std::set<u32>(face0.begin(), face0.end()) == (std::set<u32>{hinge[0], hinge[1], hinge[2]}));
        EXPECT_TRUE(std::set<u32>(face1.begin(), face1.end()) == (std::set<u32>{hinge[0], hinge[1], hinge[3]}));
    }
    EXPECT_TRUE(d.validate());
    EXPECT_GE(d.colorCount(), 4U);
    EXPECT_TRUE(d.springs.empty() && d.tets.empty() && d.rods.empty());
}

TEST(DeformableDerivationTest, ClothRejectsNonManifoldAndInconsistentlyWoundEdges) {
    const std::vector<Eigen::Vector3d> points = {Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(),
                                                 Eigen::Vector3d::UnitY(), Eigen::Vector3d(1.0, 1.0, 0.0),
                                                 Eigen::Vector3d::UnitZ()};
    EXPECT_FALSE(deriveCloth(points, {{0, 1, 2}, {1, 0, 3}, {0, 1, 4}})) << "an edge of three faces";
    EXPECT_FALSE(deriveCloth(points, {{0, 1, 2}, {0, 1, 3}})) << "a shared edge wound alike";
    EXPECT_FALSE(deriveCloth(points, {{0, 1, 1}})) << "a degenerate triangle";
    EXPECT_TRUE(deriveCloth(points, {{0, 1, 2}, {1, 0, 3}}));
}

TEST(DeformableDerivationTest, SolidsAndRodsColorTheirElementsApart) {
    const geometry::TetMesh box =
        geometry::boxTets(Eigen::Vector3d::Constant(0.2), {2, 2, 2}, Eigen::Vector3d::Zero()).unwrap();
    const DeformableDerivation solid = deriveSolid(box).unwrap();
    EXPECT_EQ(solid.tets, box.tets());
    EXPECT_EQ(solid.adjacency[static_cast<usize>(ElementKind::Tets)].entries.size(), 4U * box.tetCount());
    EXPECT_GE(solid.colorCount(), 4U);

    const geometry::Polyline line =
        geometry::Polyline::create({Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(), Eigen::Vector3d(2.0, 0.0, 0.0),
                                    Eigen::Vector3d::UnitY(), Eigen::Vector3d(0.0, 2.0, 0.0)},
                                   {0, 3, 5})
            .unwrap();
    const DeformableDerivation rod = deriveRod(line).unwrap();
    EXPECT_EQ(rod.segments, (std::vector<std::array<u32, 2>>{{0, 1}, {1, 2}, {3, 4}}));
    EXPECT_EQ(rod.springs, rod.segments);
    EXPECT_EQ(rod.rods, (std::vector<std::array<u32, 3>>{{0, 1, 2}}));
    EXPECT_EQ(rod.colors, (std::vector<u32>{0, 1, 2, 0, 1}));
    EXPECT_EQ(rod.color_vertices, (std::vector<u32>{0, 3, 1, 4, 2}));
    EXPECT_EQ(rod.color_offsets, (std::vector<u32>{0, 2, 4, 5}));
}

TEST(DeformableDerivationTest, ValidateCatchesABrokenColoringOrAdjacency) {
    const geometry::UvSurface sheet = flatSheet(2, 2);
    DeformableDerivation d = deriveCloth(sheet.positions, sheet.triangles).unwrap();
    DeformableDerivation same_color = d;
    same_color.colors[d.triangles[0][1]] = d.colors[d.triangles[0][0]];
    EXPECT_FALSE(same_color.validate());
    DeformableDerivation moved = d;
    std::swap(moved.adjacency[1].entries[0], moved.adjacency[1].entries.back());
    EXPECT_FALSE(moved.validate());
}

TEST(DeformableDerivationTest, PinBoxesHoldThePointsOnTheirFlatFaces) {
    const geometry::UvSurface sheet = flatSheet(2, 2);
    const std::vector<u32> held = pointsInBoxes(
        sheet.positions, {geometry::AxisAlignedBound3d(Eigen::Vector3d::Zero(), Eigen::Vector3d(0.6, 0.0, 0.0))});
    EXPECT_EQ(held, (std::vector<u32>{0, 1, 2}));
}

TEST(DeformableDerivationTest, TwoSidedSheetsRideTheirParticlesWithRingNormalsFacingEachSide) {
    const geometry::UvSurface sheet = flatSheet(3, 3);
    const geometry::UvSurface render = geometry::twoSided(sheet);
    const usize n = sheet.positions.size();
    ASSERT_EQ(render.positions.size(), 2 * n);
    ASSERT_EQ(render.triangles.size(), 2 * sheet.triangles.size());
    const geometry::MeshEmbedding embedding = embedOnSheet(sheet.positions, sheet.triangles, render).unwrap();
    for (usize v = 0; v < n; ++v) {
        EXPECT_GT(ringNormal(render, embedding, v).z(), 0.0) << v;
        EXPECT_LT(ringNormal(render, embedding, v + n).z(), 0.0) << v;
        EXPECT_EQ(embedding.corners[v + n], Eigen::Vector4i::Constant(static_cast<i32>(v)));
        EXPECT_EQ(placed(embedding, sheet.positions, v + n), sheet.positions[v]);
    }
}

TEST(DeformableDerivationTest, OffSheetPointsFollowTheirNearestTriangle) {
    const geometry::UvSurface sheet = flatSheet(2, 2);
    geometry::UvSurface render;
    render.positions = {Eigen::Vector3d(0.1, 0.05, 0.002), Eigen::Vector3d(0.5, 0.3, -0.001),
                        Eigen::Vector3d(0.7, 0.1, 0.0)};
    render.uvs = {Eigen::Vector2d::Zero(), Eigen::Vector2d::UnitX(), Eigen::Vector2d::UnitY()};
    render.triangles = {{0, 1, 2}};
    const geometry::MeshEmbedding embedding = embedOnSheet(sheet.positions, sheet.triangles, render).unwrap();
    for (usize v = 0; v < render.positions.size(); ++v) {
        EXPECT_LT((placed(embedding, sheet.positions, v) - render.positions[v]).norm(), 1e-7) << v;
        EXPECT_GE(embedding.weights[v].minCoeff(), 0.0F);
    }
    EXPECT_NEAR(embedding.offsets[0].z(), 0.002F, 1e-7F);
    EXPECT_NEAR(embedding.offsets[2].x(), 0.1F, 1e-7F) << "beyond the sheet, the offset spans the gap";
}

TEST(DeformableDerivationTest, BoundarySurfacesSplitTheBoxSidesAndWindOutward) {
    const geometry::TetMesh box =
        geometry::boxTets(Eigen::Vector3d::Constant(0.2), {2, 2, 2}, Eigen::Vector3d::Zero()).unwrap();
    const geometry::UvSurface render = geometry::boundarySurface(box);
    // Each side has its own 3 x 3 vertices.
    EXPECT_EQ(render.positions.size(), 6U * 9U);
    EXPECT_EQ(render.triangles.size(), 6U * 8U);
    const geometry::MeshEmbedding embedding = embedInSolid(box, render).unwrap();
    const Eigen::Vector3d center = Eigen::Vector3d::Constant(0.1);
    for (const std::array<u32, 3> &t : render.triangles) {
        const Eigen::Vector3d &a = render.positions[t[0]];
        const Eigen::Vector3d n = (render.positions[t[1]] - a).cross(render.positions[t[2]] - a);
        EXPECT_GT(n.dot(a - center), 0.0);
    }
    for (usize v = 0; v < render.positions.size(); ++v) {
        EXPECT_GT(ringNormal(render, embedding, v).dot(render.positions[v] - center), 0.0) << v;
        EXPECT_TRUE((render.uvs[v].array() >= 0.0).all() && (render.uvs[v].array() <= 1.0).all());
        EXPECT_EQ(embedding.corners[v][0], embedding.corners[v][3]) << "a boundary point is its particle";
    }
}

TEST(DeformableDerivationTest, InteriorPointsFollowTheTetsEnclosingThem) {
    const geometry::TetMesh box =
        geometry::boxTets(Eigen::Vector3d::Ones(), {2, 2, 2}, Eigen::Vector3d::Zero()).unwrap();
    geometry::UvSurface render;
    render.positions = {Eigen::Vector3d(0.1, 0.2, 0.3), Eigen::Vector3d(0.9, 0.2, 0.3),
                        Eigen::Vector3d(0.45, 0.85, 0.3)};
    render.uvs = {Eigen::Vector2d::Zero(), Eigen::Vector2d::UnitX(), Eigen::Vector2d::UnitY()};
    render.triangles = {{0, 1, 2}};
    const geometry::MeshEmbedding embedding = embedInSolid(box, render).unwrap();
    for (usize v = 0; v < render.positions.size(); ++v) {
        EXPECT_LT((placed(embedding, box.positions(), v) - render.positions[v]).norm(), 1e-6);
        EXPECT_GE(embedding.weights[v].minCoeff(), 0.0F);
    }
}

TEST(DeformableDerivationTest, TubesRingEachPointAtItsRadiusAndTurnWithItsTangent) {
    const geometry::Polyline line =
        geometry::linePolyline(Eigen::Vector3d::Zero(), Eigen::Vector3d(0.8, 0.0, 0.0), 4).unwrap();
    const geometry::UvSurface render = geometry::tubeSurface(line, 0.01).unwrap();
    ASSERT_EQ(render.positions.size(), 5U * geometry::tube_sides);
    EXPECT_EQ(render.triangles.size(), 4U * geometry::tube_sides * 2U);
    const geometry::MeshEmbedding embedding = embedOnRod(line, render).unwrap();
    for (usize v = 0; v < render.positions.size(); ++v) {
        const Eigen::Vector3d &p = render.positions[v];
        EXPECT_NEAR(std::hypot(p.y(), p.z()), 0.01, 1e-12);
        EXPECT_LT((placed(embedding, line.positions(), v) - p).norm(), 1e-7);
        const i32 particle = static_cast<i32>(v / geometry::tube_sides);
        EXPECT_EQ(embedding.corners[v],
                  Eigen::Vector4i(particle, std::max(particle - 1, 0), std::min(particle + 1, 4), particle));
        EXPECT_GT(embedding.axes[v].x(), 0.0F);
    }
    for (const std::array<u32, 3> &t : render.triangles) {
        const Eigen::Vector3d &a = render.positions[t[0]];
        const Eigen::Vector3d n = (render.positions[t[1]] - a).cross(render.positions[t[2]] - a);
        EXPECT_GT(n.dot(Eigen::Vector3d(0.0, a.y(), a.z())), 0.0);
    }
    EXPECT_FALSE(geometry::tubeSurface(line, 0.0));
}

} // namespace
} // namespace vernon::physics

#include "render/scene/geometry_table.h"
#include "render/scene/terrain_patch.h"
#include "render_scene_ops.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <map>
#include <utility>

namespace vernon::render {
namespace {

constexpr f64 earth_radius = 6.371e6;

/// A patch of `resolution` cells per side on face `face`, with heights rising along the grid.
TerrainPatch slopedPatch(u32 face, u32 resolution, Eigen::Vector2d center, f64 extent, f64 radius) {
    TerrainPatch patch;
    patch.face = testing::cubeFace(face);
    patch.center = center;
    patch.extent = extent;
    patch.radius = radius;
    patch.resolution = resolution;
    const u32 side = resolution + 1;
    for (u32 vertex = 0; vertex < side * side; ++vertex) {
        patch.heights.push_back(static_cast<f32>(vertex % side) * 2.0F + static_cast<f32>(vertex / side));
    }
    patch.layer_weights.assign(static_cast<usize>(resolution) * resolution, {0, 0, 0, 0});
    patch.skirt_depth = 5.0F;
    return patch;
}

GeometryDesc terrainDesc(TerrainPatch patch) {
    return terrainGeometry(std::make_shared<const TerrainPatch>(std::move(patch)));
}

TEST(TerrainPatchTest, GridPointsLieAtTheirHeightAboveTheSphereAlongTheirFacePoint) {
    const TerrainPatch patch = slopedPatch(4, 8, {0.25, -0.5}, 0.125, earth_radius);
    ASSERT_TRUE(validateTerrainPatch(patch));
    const Eigen::Vector3d origin = terrainPatchOrigin(patch);
    EXPECT_NEAR(origin.norm(), earth_radius, 1.0e-6);
    EXPECT_GT(origin.dot(patch.face.col(2)), 0.0);
    EXPECT_LT(terrainPatchPoint(patch, 4.0, 4.0, 0.0).norm(), 1.0e-6);
    for (const auto &[column, row] : std::array<std::pair<f64, f64>, 3>{{{0.0, 0.0}, {8.0, 3.0}, {2.0, 8.0}}}) {
        const f64 height = 100.0 + column;
        const Eigen::Vector3d world = origin + terrainPatchPoint(patch, column, row, height);
        const Eigen::Vector2d face_point =
            patch.center + (Eigen::Vector2d(column, row) / 8.0 - Eigen::Vector2d::Constant(0.5)) * patch.extent;
        const Eigen::Vector3d direction =
            (patch.face * Eigen::Vector3d(face_point.x(), face_point.y(), 1.0)).normalized();
        EXPECT_NEAR(world.norm(), earth_radius + height, 1.0e-6);
        EXPECT_NEAR(world.normalized().dot(direction), 1.0, 1.0e-12);
    }
}

TEST(TerrainPatchTest, PlaneGridPointsLieAtTheirHeightAboveThePlaneAlongTheirFacePoint) {
    TerrainPatch patch = slopedPatch(2, 8, {0.25, -0.5}, 0.125, 1000.0);
    patch.surface = TerrainSurface::Plane;
    for (f32 &height : patch.heights) {
        height -= 2000.0F;
    }
    ASSERT_TRUE(validateTerrainPatch(patch)) << "a plane has no center to reach below";
    const Eigen::Vector3d origin = terrainPatchOrigin(patch);
    EXPECT_TRUE(origin.isApprox(patch.face * Eigen::Vector3d(250.0, -500.0, 0.0)));
    for (const auto &[column, row] : std::array<std::pair<f64, f64>, 3>{{{0.0, 0.0}, {8.0, 3.0}, {2.0, 8.0}}}) {
        const f64 height = 100.0 + column;
        const Eigen::Vector2d face_point =
            patch.center + (Eigen::Vector2d(column, row) / 8.0 - Eigen::Vector2d::Constant(0.5)) * patch.extent;
        const Eigen::Vector3d expected =
            patch.face * Eigen::Vector3d(face_point.x() * 1000.0, face_point.y() * 1000.0, height);
        EXPECT_LT((origin + terrainPatchPoint(patch, column, row, height) - expected).norm(), 1.0e-9);
    }
}

TEST(TerrainPatchTest, HeightCodesSpanThePatchsHeightsAndDecodeWithinHalfAStep) {
    TerrainPatch patch = slopedPatch(0, 8, {0.0, 0.0}, 0.25, earth_radius);
    const TerrainHeightCodes encoded = encodeTerrainHeights(patch);
    EXPECT_EQ(encoded.min, 0.0F);
    EXPECT_EQ(encoded.max, 24.0F);
    ASSERT_EQ(encoded.codes.size(), patch.heights.size());
    const f32 half_step = (encoded.max - encoded.min) / (2.0F * 255.0F);
    for (usize vertex = 0; vertex < patch.heights.size(); ++vertex) {
        EXPECT_NEAR(encoded.height(vertex), patch.heights[vertex], half_step * 1.001F) << vertex;
    }
    EXPECT_EQ(encoded.height(0), encoded.min);
    EXPECT_EQ(encoded.height(patch.heights.size() - 1), encoded.max);

    std::fill(patch.heights.begin(), patch.heights.end(), 7.5F);
    const TerrainHeightCodes flat = encodeTerrainHeights(patch);
    for (usize vertex = 0; vertex < patch.heights.size(); ++vertex) {
        EXPECT_EQ(flat.height(vertex), 7.5F) << vertex;
    }
}

TEST(TerrainPatchTest, TheGridAndSkirtAreClosedOverTheGridAndWindOutward) {
    for (const u32 resolution : {1U, 2U, 7U}) {
        SCOPED_TRACE(resolution);
        const TerrainGrid grid = makeTerrainGrid(resolution);
        const u32 side = resolution + 1;
        ASSERT_EQ(grid.coordinates.size(), (side * side) + (4 * resolution));
        ASSERT_EQ(grid.indices.size(), terrainGridIndexCount(resolution));
        // Each directed edge once means a consistent winding; every edge between grid vertices also appears reversed,
        // so the skirt closes the grid's boundary.
        std::map<std::pair<u32, u32>, u32> directed;
        for (usize first = 0; first < grid.indices.size(); first += 3) {
            for (usize corner = 0; corner < 3; ++corner) {
                const u32 from = grid.indices[first + corner];
                const u32 to = grid.indices[first + ((corner + 1) % 3)];
                ASSERT_LT(from, grid.coordinates.size());
                const u32 uses = ++directed[std::make_pair(from, to)];
                EXPECT_EQ(uses, 1U);
            }
        }
        for (const auto &entry : directed) {
            const auto [from, to] = entry.first;
            if (grid.coordinates[from].z() == 0.0F && grid.coordinates[to].z() == 0.0F) {
                EXPECT_EQ(directed.count(std::make_pair(to, from)), 1U) << from << " " << to;
            }
        }
        // On a flat patch the grid faces away from the sphere's center and the skirt away from the patch's center.
        TerrainPatch patch = slopedPatch(1, resolution, {0.0, 0.5}, 0.5, 1000.0);
        std::fill(patch.heights.begin(), patch.heights.end(), 0.0F);
        const Eigen::Vector3d origin = terrainPatchOrigin(patch);
        for (usize first = 0; first < grid.indices.size(); first += 3) {
            std::array<Eigen::Vector3d, 3> points;
            for (usize corner = 0; corner < 3; ++corner) {
                const Eigen::Vector3f &vertex = grid.coordinates[grid.indices[first + corner]];
                points[corner] = terrainPatchPoint(patch, vertex.x(), vertex.y(), -vertex.z() * patch.skirt_depth);
            }
            const Eigen::Vector3d normal = (points[1] - points[0]).cross(points[2] - points[0]);
            const Eigen::Vector3d centroid = (points[0] + points[1] + points[2]) / 3.0;
            const bool skirt = grid.coordinates[grid.indices[first]].z() +
                                   grid.coordinates[grid.indices[first + 1]].z() +
                                   grid.coordinates[grid.indices[first + 2]].z() >
                               0.0F;
            const Eigen::Vector3d outward =
                skirt ? Eigen::Vector3d(centroid - origin.normalized() * centroid.dot(origin.normalized()))
                      : Eigen::Vector3d(origin + centroid);
            EXPECT_GT(normal.dot(outward), 0.0) << "triangle " << first / 3;
        }
    }
}

TEST(GeometryTableTest, TerrainRowsDrawOneSectionOfTheirGridWithinTheirBounds) {
    GeometryTable table;
    const TerrainPatch patch = slopedPatch(2, 4, {-0.5, 0.25}, 0.25, earth_radius);
    const GeometryHandle handle = table.add(terrainDesc(patch)).unwrap();
    const Geometry &row = table.find(handle).unwrap().get().value;
    EXPECT_EQ(row.kind, terrainKind());
    EXPECT_EQ(row.payload, nullptr) << "a terrain draws the shared grid of its resolution";
    ASSERT_EQ(row.sections.size(), 1U);
    EXPECT_EQ(row.sections.front(), (GeometrySection{0, terrainGridIndexCount(4), 0}));
    const TerrainGrid grid = makeTerrainGrid(4);
    const TerrainHeightCodes drawn = encodeTerrainHeights(patch);
    for (const Eigen::Vector3f &vertex : grid.coordinates) {
        const f64 height = drawn.height((static_cast<usize>(vertex.y()) * 5) + static_cast<usize>(vertex.x()));
        const Eigen::Vector3f point =
            terrainPatchPoint(patch, vertex.x(), vertex.y(), height - (vertex.z() * patch.skirt_depth)).cast<f32>();
        EXPECT_TRUE(row.bounds.inBound(point, 0.0F)) << point.transpose();
    }
    EXPECT_TRUE(table.validate());

    EXPECT_FALSE(table.write(handle, testing::triangleGeometry(0.0F).input));
    ASSERT_TRUE(table.set(handle, testing::triangleGeometry(0.0F)));
    EXPECT_EQ(table.find(handle).unwrap().get().value.kind, staticMeshKind());
    EXPECT_TRUE(table.validate());
}

TEST(GeometryTableTest, RejectsTerrainWithoutAValidPatchOrWithAMesh) {
    const TerrainPatch patch = slopedPatch(0, 2, {0.0, 0.0}, 0.5, 100.0);
    ASSERT_TRUE(makeGeometry(terrainDesc(patch)));
    TerrainPatch flowing = patch;
    flowing.water.assign(flowing.layer_weights.size(), {200, terrain_patch_still_flow, 90, 0});
    EXPECT_TRUE(makeGeometry(terrainDesc(flowing)));
    std::vector<std::pair<const char *, GeometryDesc>> rejected;
    rejected.emplace_back("a mesh", GeometryDesc{terrainKind(), testing::triangleGeometry(0.0F).input});
    rejected.emplace_back("no patch", terrainGeometry(nullptr));
    rejected.emplace_back("no input", GeometryDesc{terrainKind(), nullptr});
    GeometryDesc dynamic = terrainDesc(patch);
    dynamic.usage = GeometryUsage::Dynamic;
    rejected.emplace_back("dynamic", dynamic);
    rejected.emplace_back("a mesh kind with a patch", GeometryDesc{staticMeshKind(), terrainDesc(patch).input});
    const auto broken = [&](const char *name, auto &&edit) {
        TerrainPatch copy = patch;
        edit(copy);
        rejected.emplace_back(name, terrainDesc(std::move(copy)));
    };
    broken("no cells", [](TerrainPatch &p) { p.resolution = 0; });
    broken("too many cells", [](TerrainPatch &p) { p.resolution = max_terrain_resolution + 1; });
    broken("a height short", [](TerrainPatch &p) { p.heights.pop_back(); });
    broken("a weight short", [](TerrainPatch &p) { p.layer_weights.pop_back(); });
    broken("a water cell short",
           [](TerrainPatch &p) { p.water.assign(p.layer_weights.size() - 1, terrain_patch_dry_water); });
    broken("a non-finite height", [](TerrainPatch &p) { p.heights[3] = std::numeric_limits<f32>::quiet_NaN(); });
    broken("a left-handed face", [](TerrainPatch &p) { p.face.col(0) = -p.face.col(0); });
    broken("a skewed face", [](TerrainPatch &p) { p.face(0, 1) = 0.25; });
    broken("off the face", [](TerrainPatch &p) { p.center.x() = 0.8; });
    broken("no extent", [](TerrainPatch &p) { p.extent = 0.0; });
    broken("no radius", [](TerrainPatch &p) { p.radius = 0.0; });
    broken("a negative skirt", [](TerrainPatch &p) { p.skirt_depth = -1.0F; });
    broken("below the center", [](TerrainPatch &p) { p.heights[0] = -100.0F; });
    for (const auto &[name, desc] : rejected) {
        EXPECT_FALSE(makeGeometry(desc)) << name;
    }
}

} // namespace
} // namespace vernon::render
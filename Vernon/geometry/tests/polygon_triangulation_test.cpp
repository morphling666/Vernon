#include "geometry/surface_mesh/polygon_triangulation.h"

#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <random>

using namespace vernon;
using namespace vernon::geometry;

namespace {

using Triangles = std::vector<std::array<u32, 3>>;

std::vector<Eigen::Vector3f> planar(const std::vector<Eigen::Vector2f> &points,
                                    const Eigen::Isometry3f &placement = Eigen::Isometry3f::Identity()) {
    std::vector<Eigen::Vector3f> result;
    for (const Eigen::Vector2f &point : points) {
        result.push_back(placement * Eigen::Vector3f(point.x(), point.y(), 0.0F));
    }
    return result;
}

f64 signedArea(const Eigen::Vector2f &a, const Eigen::Vector2f &b, const Eigen::Vector2f &c) {
    return 0.5 *
           ((static_cast<f64>(b.x() - a.x()) * (c.y() - a.y())) - (static_cast<f64>(b.y() - a.y()) * (c.x() - a.x())));
}

/// A valid triangulation of the simple ccw polygon `points` whose triangles are all ccw and tile its area.
void expectTiles(const std::vector<Eigen::Vector2f> &points, const Triangles &triangles) {
    ASSERT_TRUE(isPolygonTriangulation(points.size(), triangles));
    f64 polygon = 0.0;
    for (usize i = 0; i < points.size(); ++i) {
        polygon += signedArea(Eigen::Vector2f::Zero(), points[i], points[(i + 1) % points.size()]);
    }
    f64 tiled = 0.0;
    for (const std::array<u32, 3> &triangle : triangles) {
        const f64 area = signedArea(points[triangle[0]], points[triangle[1]], points[triangle[2]]);
        EXPECT_GT(area, 0.0);
        tiled += area;
    }
    EXPECT_NEAR(tiled, polygon, 1e-5 * polygon);
}

f64 smallestAngle(const std::vector<Eigen::Vector2f> &points, const Triangles &triangles) {
    f64 smallest = EIGEN_PI;
    for (const std::array<u32, 3> &triangle : triangles) {
        for (usize corner = 0; corner < 3; ++corner) {
            const Eigen::Vector2d at = points[triangle[corner]].cast<f64>();
            const Eigen::Vector2d to = points[triangle[(corner + 1) % 3]].cast<f64>() - at;
            const Eigen::Vector2d from = points[triangle[(corner + 2) % 3]].cast<f64>() - at;
            smallest = std::min(smallest, std::acos(to.normalized().dot(from.normalized())));
        }
    }
    return smallest;
}

bool hasEdge(const Triangles &triangles, u32 a, u32 b) {
    return std::any_of(triangles.begin(), triangles.end(), [&](const std::array<u32, 3> &triangle) {
        return std::count(triangle.begin(), triangle.end(), a) != 0 &&
               std::count(triangle.begin(), triangle.end(), b) != 0;
    });
}

Eigen::Isometry3f randomPlacement(std::mt19937 &random) {
    std::uniform_real_distribution<f32> unit(-1.0F, 1.0F);
    Eigen::Isometry3f placement = Eigen::Isometry3f::Identity();
    placement.rotate(
        Eigen::Quaternionf(Eigen::Vector4f(unit(random), unit(random), unit(random), unit(random))).normalized());
    placement.pretranslate(Eigen::Vector3f(unit(random), unit(random), unit(random)) * 10.0F);
    return placement;
}

/// Points at random radii in ccw order about the origin, which sees all of them: each angle is jittered within the
/// first 0.4 of its n-th of the turn, so consecutive angles stay less than pi apart.
std::vector<Eigen::Vector2f> randomStar(std::mt19937 &random, usize n) {
    const f32 slot = 2.0F * static_cast<f32>(EIGEN_PI) / static_cast<f32>(n);
    std::uniform_real_distribution<f32> jitter(0.0F, 0.4F * slot);
    std::uniform_real_distribution<f32> radius(0.2F, 1.0F);
    std::vector<Eigen::Vector2f> points;
    for (usize i = 0; i < n; ++i) {
        const f32 angle = (static_cast<f32>(i) * slot) + jitter(random);
        points.push_back(radius(random) * Eigen::Vector2f(std::cos(angle), std::sin(angle)));
    }
    return points;
}

TEST(PolygonTriangulationTest, ConcavePolygonsGetTrianglesInsideThem) {
    // The fan from vertex 0 would cover the notch at vertex 3 with a clockwise triangle.
    const std::vector<Eigen::Vector2f> notched{{0, 0}, {4, 0}, {4, 3}, {2, 1}, {0, 3}};
    const Eigen::Isometry3f placement(Eigen::AngleAxisf(0.7F, Eigen::Vector3f(1, 2, 3).normalized()));

    expectTiles(notched, triangulatePolygon(planar(notched, placement)));
}

TEST(PolygonTriangulationTest, ConvexQuadsTakeTheDelaunayDiagonal) {
    const std::vector<Eigen::Vector2f> rhombus{{-2, 0}, {0, -1}, {2, 0}, {0, 1}};
    const std::vector<Eigen::Vector2f> shifted{{0, -1}, {2, 0}, {0, 1}, {-2, 0}};

    EXPECT_TRUE(hasEdge(triangulatePolygon(planar(rhombus)), 1, 3));
    EXPECT_TRUE(hasEdge(triangulatePolygon(planar(shifted)), 0, 2));
    expectTiles(rhombus, triangulatePolygon(planar(rhombus)));
}

TEST(PolygonTriangulationTest, DelaunayMaximizesTheSmallestAngle) {
    std::vector<Eigen::Vector2f> ellipse;
    Triangles fan;
    for (u32 i = 0; i < 16; ++i) {
        const f32 angle = 2.0F * static_cast<f32>(EIGEN_PI) * static_cast<f32>(i) / 16.0F;
        ellipse.emplace_back(3.0F * std::cos(angle), std::sin(angle));
        if (i >= 2) {
            fan.push_back({0, i - 1, i});
        }
    }

    const Triangles triangles = triangulatePolygon(planar(ellipse));

    expectTiles(ellipse, triangles);
    EXPECT_GT(smallestAngle(ellipse, triangles), smallestAngle(ellipse, fan));
}

TEST(PolygonTriangulationTest, TilesRandomStarPolygonsInAnyPlane) {
    for (u32 seed = 0; seed < 200; ++seed) {
        std::mt19937 random(seed);
        const std::vector<Eigen::Vector2f> star = randomStar(random, 3 + (seed % 40));

        expectTiles(star, triangulatePolygon(planar(star, randomPlacement(random))));
        if (::testing::Test::HasFailure()) {
            FAIL() << "seed " << seed;
        }
    }
}

TEST(PolygonTriangulationTest, TriangulatesNonPlanarAndSelfIntersectingLoops) {
    for (u32 seed = 0; seed < 200; ++seed) {
        std::mt19937 random(seed);
        std::uniform_real_distribution<f32> noise(-1.0F, 1.0F);
        std::vector<Eigen::Vector3f> loop = planar(randomStar(random, 4 + (seed % 20)));
        for (Eigen::Vector3f &point : loop) {
            point += Eigen::Vector3f(noise(random), noise(random), noise(random)) * (seed % 2 == 0 ? 0.3F : 2.0F);
        }

        ASSERT_TRUE(isPolygonTriangulation(loop.size(), triangulatePolygon(loop))) << "seed " << seed;
    }
}

TEST(PolygonTriangulationTest, CrossingEdgesFallBackToMinimumDihedral) {
    const std::vector<Eigen::Vector3f> figure_eight = planar({{0, 0}, {3, 3}, {3, 0}, {0, 1}});

    const Triangles triangles = triangulatePolygon(figure_eight);

    EXPECT_TRUE(isPolygonTriangulation(figure_eight.size(), triangles));
    EXPECT_EQ(triangles, minimumDihedralTriangulation(figure_eight));
}

TEST(PolygonTriangulationTest, MinimumDihedralKeepsAFoldOnItsCrease) {
    // A 2 x 1 strip bent 45 degrees along x = 1, the edge between vertices 1 and 4.
    const std::vector<Eigen::Vector3f> folded{{0, 0, 0}, {1, 0, 0}, {2, 0, 1}, {2, 1, 1}, {1, 1, 0}, {0, 1, 0}};

    const Triangles triangles = minimumDihedralTriangulation(folded);

    ASSERT_TRUE(isPolygonTriangulation(folded.size(), triangles));
    EXPECT_TRUE(hasEdge(triangles, 1, 4));
    for (const std::array<u32, 3> &triangle : triangles) {
        const bool flat = std::all_of(triangle.begin(), triangle.end(), [&](u32 v) { return folded[v].x() <= 1.0F; });
        const bool raised = std::all_of(triangle.begin(), triangle.end(), [&](u32 v) { return folded[v].x() >= 1.0F; });
        EXPECT_TRUE(flat || raised);
    }
}

TEST(PolygonTriangulationTest, MinimumDihedralPrefersTheSmallerFoldOverTheSmallerArea) {
    // Diagonal 0-2 folds by 2.12 radians over an area of 5; diagonal 1-3 folds by 2.00 over 5.26.
    const std::vector<Eigen::Vector3f> skew{{0, 0, 0}, {2, 0, 1}, {2, 1, 0}, {0, 1, 3}};

    EXPECT_TRUE(hasEdge(minimumDihedralTriangulation(skew), 1, 3));
}

TEST(PolygonTriangulationTest, DegenerateLoopsStillGetATriangulation) {
    const std::vector<Eigen::Vector3f> collinear = planar({{0, 0}, {1, 0}, {2, 0}, {3, 0}, {4, 0}});
    const std::vector<Eigen::Vector3f> repeated = planar({{0, 0}, {1, 0}, {1, 0}, {1, 1}, {0, 1}});
    const std::vector<Eigen::Vector3f> point(4, Eigen::Vector3f(1, 2, 3));

    for (const std::vector<Eigen::Vector3f> &loop : {collinear, repeated, point}) {
        EXPECT_TRUE(isPolygonTriangulation(loop.size(), triangulatePolygon(loop)));
    }
}

TEST(PolygonTriangulationTest, RecognizesOnlyTriangulationsOfTheLoop) {
    EXPECT_TRUE(isPolygonTriangulation(4, {{0, 1, 2}, {0, 2, 3}}));
    EXPECT_TRUE(isPolygonTriangulation(4, {{1, 2, 3}, {3, 0, 1}}));
    EXPECT_FALSE(isPolygonTriangulation(4, {{0, 1, 2}}));
    EXPECT_FALSE(isPolygonTriangulation(4, {{0, 2, 1}, {0, 3, 2}}));
    EXPECT_FALSE(isPolygonTriangulation(4, {{0, 1, 2}, {0, 1, 2}}));
    EXPECT_FALSE(isPolygonTriangulation(4, {{0, 1, 2}, {0, 2, 4}}));
    EXPECT_FALSE(isPolygonTriangulation(5, {{0, 1, 2}, {0, 2, 3}, {0, 2, 3}}));
    EXPECT_FALSE(isPolygonTriangulation(2, {}));
}

} // namespace

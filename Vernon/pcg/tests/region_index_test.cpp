#include "pcg/layout/region_index.h"

#include <algorithm>
#include <cmath>
#include <gtest/gtest.h>
#include <limits>
#include <random>

using namespace vernon;
using namespace vernon::pcg;
using namespace vernon::pcg;

namespace {

constexpr u32 k_ring_regions = 24;
constexpr u32 k_line_regions = 8;
constexpr u32 k_queries = 4000;
constexpr f64 k_extent = 400.0;
constexpr f64 k_pi = 3.14159265358979323846;

f64 distanceToSegment(Point2 p, Point2 a, Point2 b) {
    const f64 abx = b[0] - a[0];
    const f64 aby = b[1] - a[1];
    const f64 t = std::clamp(((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / (abx * abx + aby * aby + 1e-18), 0.0, 1.0);
    return std::hypot(p[0] - a[0] - t * abx, p[1] - a[1] - t * aby);
}

struct Ring {
    std::vector<Point2> points;
    u32 region;
};

bool insideRing(const Ring &ring, Point2 p) {
    bool inside = false;
    for (usize k = 0; k < ring.points.size(); ++k) {
        const Point2 a = ring.points[k];
        const Point2 b = ring.points[(k + 1) % ring.points.size()];
        if (((a[1] > p[1]) != (b[1] > p[1])) && (p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1] + 1e-18) + a[0])) {
            inside = !inside;
        }
    }
    return inside;
}

f64 ringDistance(const Ring &ring, Point2 p) {
    f64 nearest = std::numeric_limits<f64>::infinity();
    for (usize k = 0; k < ring.points.size(); ++k) {
        nearest = std::min(nearest, distanceToSegment(p, ring.points[k], ring.points[(k + 1) % ring.points.size()]));
    }
    return nearest;
}

struct Scene {
    std::vector<Ring> rings;
    RegionShapes shapes;
};

/// Star-shaped (often concave) rings, some regions with two rings, and buffered polylines.
Scene randomScene(std::mt19937 &rng) {
    std::uniform_real_distribution<f64> coord(0.0, k_extent);
    std::uniform_real_distribution<f64> unit(0.0, 1.0);
    Scene scene;
    RegionShapes &shapes = scene.shapes;
    shapes.region_count = k_ring_regions + k_line_regions;
    shapes.ring_offsets.push_back(0);
    for (u32 region = 0; region < k_ring_regions; ++region) {
        const u32 rings = region % 5 == 0 ? 2 : 1;
        for (u32 r = 0; r < rings; ++r) {
            const Point2 center{coord(rng), coord(rng)};
            const u32 count = 3 + static_cast<u32>(unit(rng) * 12.0);
            const f64 size = 5.0 + unit(rng) * 40.0;
            Ring ring{{}, region};
            for (u32 k = 0; k < count; ++k) {
                const f64 angle = 2.0 * k_pi * static_cast<f64>(k) / static_cast<f64>(count);
                const f64 reach = size * (0.3 + 0.7 * unit(rng));
                ring.points.push_back({center[0] + reach * std::cos(angle), center[1] + reach * std::sin(angle)});
            }
            shapes.ring_points.insert(shapes.ring_points.end(), ring.points.begin(), ring.points.end());
            shapes.ring_offsets.push_back(static_cast<u32>(shapes.ring_points.size()));
            shapes.ring_region.push_back(region);
            scene.rings.push_back(std::move(ring));
        }
    }
    for (u32 region = k_ring_regions; region < shapes.region_count; ++region) {
        Point2 at{coord(rng), coord(rng)};
        for (u32 s = 0; s < 6; ++s) {
            const Point2 next{at[0] + (unit(rng) - 0.5) * 60.0, at[1] + (unit(rng) - 0.5) * 60.0};
            shapes.segment_starts.push_back(at);
            shapes.segment_ends.push_back(next);
            shapes.segment_buffers.push_back(1.0 + unit(rng) * 6.0);
            shapes.segment_region.push_back(region);
            at = next;
        }
    }
    return scene;
}

bool bruteTouches(const Scene &scene, Point2 center, f64 radius, const std::vector<u8> &selected, i64 ignore) {
    const auto keeps = [&](u32 region) { return static_cast<i64>(region) != ignore && selected[region] != 0; };
    for (const Ring &ring : scene.rings) {
        if (keeps(ring.region) &&
            (insideRing(ring, center) || (radius > 0.0 && ringDistance(ring, center) <= radius))) {
            return true;
        }
    }
    const RegionShapes &shapes = scene.shapes;
    for (usize s = 0; s < shapes.segment_region.size(); ++s) {
        if (keeps(shapes.segment_region[s]) &&
            distanceToSegment(center, shapes.segment_starts[s], shapes.segment_ends[s]) <=
                shapes.segment_buffers[s] + radius) {
            return true;
        }
    }
    return false;
}

TEST(RegionIndexTest, AgreesWithBruteForce) {
    std::mt19937 rng(7);
    const Scene scene = randomScene(rng);
    for (const f64 cell : {4.0, 16.0, 1000.0}) {
        auto built = RegionIndex::build(scene.shapes, cell);
        ASSERT_TRUE(built.is_ok()) << built.unwrap_err();
        const RegionIndex index = std::move(built).unwrap();
        ASSERT_TRUE(index.validate().is_ok()) << index.validate().unwrap_err();
        EXPECT_EQ(index.regionCount(), k_ring_regions + k_line_regions);

        std::uniform_real_distribution<f64> coord(-20.0, k_extent + 20.0);
        std::uniform_real_distribution<f64> unit(0.0, 1.0);
        std::vector<u8> selected(index.regionCount());
        for (u32 q = 0; q < k_queries; ++q) {
            const Point2 p{coord(rng), coord(rng)};
            const f64 radius = q % 4 == 0 ? 0.0 : unit(rng) * 10.0;
            for (u8 &flag : selected) {
                flag = unit(rng) < 0.6 ? 1 : 0;
            }
            const i64 ignore = q % 3 == 0 ? static_cast<i64>(q % index.regionCount()) : -1;
            EXPECT_EQ(index.touches(p, radius, selected.data(), ignore),
                      bruteTouches(scene, p, radius, selected, ignore));

            const std::vector<u8> all(index.regionCount(), 1);
            EXPECT_EQ(index.touches(p, radius, nullptr, -1), bruteTouches(scene, p, radius, all, -1));

            const u32 region = q % k_ring_regions;
            bool inside = false;
            f64 nearest = std::numeric_limits<f64>::infinity();
            for (const Ring &ring : scene.rings) {
                if (ring.region == region) {
                    inside = inside || insideRing(ring, p);
                    nearest = std::min(nearest, ringDistance(ring, p));
                }
            }
            EXPECT_EQ(index.inside(p, region), inside);
            EXPECT_NEAR(index.edgeDistance(p, region), nearest, 1e-9);
        }
    }
}

TEST(RegionIndexTest, LineRegionsHaveNoInside) {
    std::mt19937 rng(11);
    const Scene scene = randomScene(rng);
    const RegionIndex index = RegionIndex::build(scene.shapes, 16.0).unwrap();
    const Point2 on_line = scene.shapes.segment_starts.front();
    EXPECT_FALSE(index.inside(on_line, k_ring_regions));
    EXPECT_TRUE(std::isinf(index.edgeDistance(on_line, k_ring_regions)));
    EXPECT_FALSE(index.inside(on_line, index.regionCount()));
}

TEST(RegionIndexTest, EmptyShapesTouchNothing) {
    RegionShapes shapes;
    shapes.ring_offsets.push_back(0);
    shapes.region_count = 2;
    const RegionIndex index = RegionIndex::build(shapes, 16.0).unwrap();
    EXPECT_TRUE(index.validate().is_ok());
    EXPECT_FALSE(index.touches({0.0, 0.0}, 100.0, nullptr, -1));
}

TEST(RegionIndexTest, RejectsMalformedShapes) {
    RegionShapes valid;
    valid.ring_points = {{0.0, 0.0}, {1.0, 0.0}, {0.0, 1.0}};
    valid.ring_offsets = {0, 3};
    valid.ring_region = {0};
    valid.region_count = 1;
    EXPECT_TRUE(RegionIndex::build(valid, 1.0).is_ok());
    EXPECT_TRUE(RegionIndex::build(valid, 0.0).is_err());

    RegionShapes small = valid;
    small.ring_points.pop_back();
    small.ring_offsets = {0, 2};
    EXPECT_TRUE(RegionIndex::build(small, 1.0).is_err());

    RegionShapes orphan = valid;
    orphan.ring_region = {1};
    EXPECT_TRUE(RegionIndex::build(orphan, 1.0).is_err());

    RegionShapes offsets = valid;
    offsets.ring_offsets = {0};
    EXPECT_TRUE(RegionIndex::build(offsets, 1.0).is_err());

    RegionShapes segment = valid;
    segment.segment_starts = {{0.0, 0.0}};
    segment.segment_ends = {{1.0, 1.0}};
    segment.segment_buffers = {-1.0};
    segment.segment_region = {0};
    EXPECT_TRUE(RegionIndex::build(segment, 1.0).is_err());

    RegionShapes nonfinite = valid;
    nonfinite.ring_points[1][0] = std::numeric_limits<f64>::quiet_NaN();
    EXPECT_TRUE(RegionIndex::build(nonfinite, 1.0).is_err());
}

} // namespace

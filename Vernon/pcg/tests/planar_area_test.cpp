#include "pcg/layout/planar_area.h"

#include <gtest/gtest.h>

#include <cmath>

using namespace vernon;
using namespace vernon::pcg;
using namespace vernon::pcg;

namespace {

constexpr f64 k_pi = 3.14159265358979323846;

void expectValid(const PlanarArea &area) {
    const auto checked = area.validate();
    EXPECT_TRUE(checked.is_ok()) << (checked.is_err() ? checked.unwrap_err() : std::string());
}

Polyline2 bend() { return {{-30.0, 0.0}, {0.0, 0.0}, {20.0, 25.0}, {50.0, 25.0}}; }

TEST(PlanarAreaTest, ShapesHaveTheirAreas) {
    const PlanarArea strip = PlanarArea::strip({{0.0, 0.0}, {40.0, 0.0}}, 3.0, LineCap::Flat);
    EXPECT_NEAR(strip.area(), 240.0, 1e-6);
    const PlanarArea rounded = PlanarArea::strip({{0.0, 0.0}, {40.0, 0.0}}, 3.0, LineCap::Round);
    // Chords within the arc tolerance give up some 2/3 of it along the arc.
    EXPECT_NEAR(rounded.area(), 240.0 + k_pi * 9.0, PlanarArea::ARC_TOLERANCE_M * 2.0 * k_pi * 3.0);
    EXPECT_NEAR(PlanarArea::disc({5.0, 5.0}, 10.0).area(), k_pi * 100.0, 0.5);
    EXPECT_NEAR(PlanarArea::box({0.0, 0.0}, {4.0, 2.0}).area(), 8.0, 1e-9);
    EXPECT_NEAR(PlanarArea::leftSide({{0.0, 0.0}, {10.0, 0.0}}, 2.0).area(), 20.0, 1e-6);
    EXPECT_TRUE(PlanarArea::leftSide({{0.0, 0.0}, {10.0, 0.0}}, 2.0).contains({5.0, 1.0}));
    EXPECT_FALSE(PlanarArea::leftSide({{0.0, 0.0}, {10.0, 0.0}}, 2.0).contains({5.0, -1.0}));
    expectValid(PlanarArea::leftSide(bend(), 6.0));
}

TEST(PlanarAreaTest, BooleansSplitAnArea) {
    const PlanarArea a = PlanarArea::strip(bend(), 4.0, LineCap::Flat);
    const PlanarArea b = PlanarArea::disc({5.0, 5.0}, 12.0);
    const PlanarArea inside = a.intersect(b);
    const PlanarArea outside = a.subtract(b);
    expectValid(inside);
    expectValid(outside);
    EXPECT_NEAR(inside.area() + outside.area(), a.area(), 1e-3);
    EXPECT_NEAR(a.unite(b).area(), a.area() + b.area() - inside.area(), 1e-3);
    EXPECT_NEAR(PlanarArea::unionAll({&a, &b}).area(), a.unite(b).area(), 1e-6);
    EXPECT_LT(inside.intersect(outside).area(), 1e-6);
}

TEST(PlanarAreaTest, BufferingClosesAndOpens) {
    const PlanarArea square = PlanarArea::box({0.0, 0.0}, {10.0, 10.0});
    EXPECT_NEAR(square.buffered(1.0, AreaJoin::Mitre).area(), 144.0, 1e-6);
    EXPECT_NEAR(square.buffered(1.0, AreaJoin::Round).area(), 100.0 + 40.0 + k_pi, 0.05);
    EXPECT_NEAR(square.buffered(-1.0, AreaJoin::Round).area(), 64.0, 1e-6);
    // A slot narrower than twice the closing distance closes.
    const PlanarArea slotted = square.subtract(PlanarArea::box({4.9, -1.0}, {5.1, 8.0}));
    EXPECT_NEAR(slotted.buffered(0.5, AreaJoin::Round).buffered(-0.5, AreaJoin::Round).area(), 100.0, 0.05);
}

TEST(PlanarAreaTest, PartsHolesAndFilling) {
    const PlanarArea framed = PlanarArea::fromRings(
        {{{0.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}, {0.0, 10.0}}, {{4.0, 4.0}, {6.0, 4.0}, {6.0, 6.0}, {4.0, 6.0}}});
    expectValid(framed);
    EXPECT_NEAR(framed.area(), 96.0, 1e-9);
    EXPECT_NEAR(framed.perimeter(), 48.0, 1e-9);
    ASSERT_EQ(framed.holes().size(), 1u);
    EXPECT_NEAR(framed.holes()[0].area(), 4.0, 1e-9);
    EXPECT_NEAR(framed.filled(4.0).area(), 100.0, 1e-9);
    EXPECT_NEAR(framed.filled(3.9).area(), 96.0, 1e-9);
    const PlanarArea two = framed.unite(PlanarArea::box({20.0, 0.0}, {21.0, 1.0}));
    ASSERT_EQ(two.parts().size(), 2u);
    EXPECT_NEAR(two.withoutParts(1.0).area(), 96.0, 1e-9);
    EXPECT_FALSE(framed.contains({5.0, 5.0}));
    EXPECT_FALSE(framed.contains({10.0, 5.0}));
    EXPECT_TRUE(framed.contains({2.0, 5.0}));
    EXPECT_NEAR(framed.distance({13.0, 14.0}), 5.0, 1e-9);
    EXPECT_EQ(framed.distance({2.0, 5.0}), 0.0);
    const auto inner = framed.interiorPoint();
    ASSERT_TRUE(inner.has_value());
    EXPECT_TRUE(framed.contains(inner.unwrap()));
    EXPECT_FALSE(PlanarArea().interiorPoint().has_value());
}

/// Whether each piece's first edge runs the way the segment of `source` nearest its middle does.
bool runsWith(const PlanarLines &pieces, const Polyline2 &source) {
    for (const Polyline2 &piece : pieces.lines()) {
        const Point2 mid{0.5 * (piece[0][0] + piece[1][0]), 0.5 * (piece[0][1] + piece[1][1])};
        f64 nearest = 1e30;
        f64 along = 0.0;
        for (usize k = 0; k + 1 < source.size(); ++k) {
            const Point2 a = source[k];
            const Point2 b = source[k + 1];
            const f64 len = std::hypot(b[0] - a[0], b[1] - a[1]);
            const f64 t =
                std::clamp(((mid[0] - a[0]) * (b[0] - a[0]) + (mid[1] - a[1]) * (b[1] - a[1])) / (len * len), 0.0, 1.0);
            const f64 d = std::hypot(a[0] + t * (b[0] - a[0]) - mid[0], a[1] + t * (b[1] - a[1]) - mid[1]);
            if (d < nearest) {
                nearest = d;
                along = (piece[1][0] - piece[0][0]) * (b[0] - a[0]) + (piece[1][1] - piece[0][1]) * (b[1] - a[1]);
            }
        }
        if (!(along > 0.0)) {
            return false;
        }
    }
    return true;
}

TEST(PlanarLinesTest, ClippedPiecesRunTheirLinesWay) {
    const PlanarArea disc = PlanarArea::disc({5.0, 5.0}, 12.0);
    const Polyline2 forward = bend();
    const Polyline2 backward(forward.rbegin(), forward.rend());
    for (const Polyline2 &line : {forward, backward}) {
        const PlanarLines lines = PlanarLines::of({line});
        const PlanarLines in = lines.inside(disc);
        const PlanarLines out = lines.outside(disc);
        ASSERT_FALSE(in.empty());
        ASSERT_FALSE(out.empty());
        EXPECT_NEAR(in.length() + out.length(), lines.length(), 1e-3);
        EXPECT_TRUE(runsWith(in, line));
        EXPECT_TRUE(runsWith(out, line));
        EXPECT_TRUE(runsWith(lines.clipped({-10.0, -10.0}, {10.0, 30.0}), line));
    }
    // A ring's boundary cut by a disc keeps the ring's turn.
    const PlanarArea square = PlanarArea::box({0.0, 0.0}, {20.0, 20.0});
    const Polyline2 ring = square.rings().front();
    EXPECT_TRUE(runsWith(square.boundary().outside(PlanarArea::disc({0.0, 0.0}, 5.0)), ring));
}

TEST(PlanarLinesTest, MergingJoinsEndToStartOnly) {
    const PlanarLines chain =
        PlanarLines::of({{{0.0, 0.0}, {1.0, 0.0}}, {{1.0, 0.0}, {2.0, 0.0}}, {{2.0, 0.0}, {3.0, 1.0}}});
    ASSERT_EQ(chain.merged().lines().size(), 1u);
    EXPECT_EQ(chain.merged().lines()[0].size(), 4u);
    // Three meeting at a point stay apart.
    const PlanarLines fork =
        PlanarLines::of({{{0.0, 0.0}, {1.0, 0.0}}, {{1.0, 0.0}, {2.0, 0.0}}, {{1.0, 0.0}, {1.0, 1.0}}});
    EXPECT_EQ(fork.merged().lines().size(), 3u);
    const PlanarLines loop = PlanarLines::of({{{0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}}, {{1.0, 1.0}, {0.0, 0.0}}});
    EXPECT_EQ(loop.merged().lines().size(), 1u);
}

TEST(PlanarAreaTest, TrianglesTileTheAreaCellByCell) {
    const PlanarArea area = PlanarArea::strip(bend(), 4.0, LineCap::Flat).subtract(PlanarArea::disc({0.0, 0.0}, 2.0));
    const Point2 lo{-16.0, -8.0};
    const Point2 hi{16.0, 24.0};
    const auto triangles = area.triangles(lo, hi, 8.0, 4.0);
    ASSERT_TRUE(triangles.is_ok());
    f64 total = 0.0;
    for (const auto &tri : triangles.unwrap()) {
        const f64 cross =
            (tri[1][0] - tri[0][0]) * (tri[2][1] - tri[0][1]) - (tri[1][1] - tri[0][1]) * (tri[2][0] - tri[0][0]);
        EXPECT_GT(cross, 0.0);
        total += 0.5 * cross;
        // No triangle crosses a grid line.
        for (usize axis = 0; axis < 2; ++axis) {
            const f64 cell = std::floor(((tri[0][axis] + tri[1][axis] + tri[2][axis]) / 3.0 - lo[axis]) / 8.0);
            for (const Point2 &p : tri) {
                EXPECT_GE(p[axis], lo[axis] + cell * 8.0 - 1e-6);
                EXPECT_LE(p[axis], lo[axis] + (cell + 1.0) * 8.0 + 1e-6);
            }
        }
    }
    // Cells cut on the 0.1 mm grid round apart from a boolean by a unit along a cell side.
    EXPECT_NEAR(total, area.intersect(PlanarArea::box(lo, hi)).area(), 16.0 * 8.0 / PlanarArea::SCALE);
    EXPECT_TRUE(area.triangles(lo, hi, 0.0, 4.0).is_err());
}

TEST(PlanarAreaTest, SimplifyKeepsEndsAndCorners) {
    const Polyline2 line{{0.0, 0.0}, {1.0, 0.001}, {2.0, 0.0}, {2.0, 5.0}};
    const Polyline2 simple = simplifyLine(line, 0.01);
    ASSERT_EQ(simple.size(), 3u);
    EXPECT_EQ(simple.front(), line.front());
    EXPECT_EQ(simple[1], line[2]);
    EXPECT_EQ(simple.back(), line.back());
}

} // namespace

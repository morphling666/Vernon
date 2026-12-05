#include "pcg/layout/road_areas.h"

#include <gtest/gtest.h>

#include <cmath>

using namespace vernon;
using namespace vernon::pcg;
using namespace vernon::pcg;

namespace {

void expectValid(const PlanarArea &area) {
    const auto checked = area.validate();
    EXPECT_TRUE(checked.is_ok()) << (checked.is_err() ? checked.unwrap_err() : std::string());
}

/// From `a` to `b` every 2 m, as road_network.py resamples a way.
Polyline2 line(Point2 a, Point2 b) {
    const i64 count = static_cast<i64>(std::ceil(std::hypot(b[0] - a[0], b[1] - a[1]) / 2.0));
    Polyline2 out;
    for (i64 k = 0; k <= count; ++k) {
        const f64 t = static_cast<f64>(k) / static_cast<f64>(count);
        out.push_back({a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t});
    }
    return out;
}

RoadWay way(Point2 a, Point2 b, i32 style) {
    RoadWay out;
    out.points = line(a, b);
    out.half_width = 4.0;
    out.reach = 6.0;
    out.sidewalk_left = true;
    out.sidewalk_right = true;
    out.style = style;
    out.marking = RoadMarking::DASHED;
    return out;
}

/// Four 60 m arms meeting at the origin, the east-west road major, each way running out from the junction.
RoadPlan crossroads() {
    std::vector<RoadWay> ways{
        way({0.0, 0.0}, {60.0, 0.0}, RoadStyle::MAJOR), way({0.0, 0.0}, {-60.0, 0.0}, RoadStyle::MAJOR),
        way({0.0, 0.0}, {0.0, 60.0}, RoadStyle::MINOR), way({0.0, 0.0}, {0.0, -60.0}, RoadStyle::MINOR)};
    RoadJunction junction{{0.0, 0.0}, {}};
    const std::array<Point2, 4> directions{Point2{1.0, 0.0}, Point2{-1.0, 0.0}, Point2{0.0, 1.0}, Point2{0.0, -1.0}};
    for (usize w = 0; w < ways.size(); ++w) {
        junction.arms.push_back({w, 0, 1, directions[w], 60.0});
    }
    return RoadPlan::of(std::move(ways), {junction}, {}).unwrap();
}

bool same(const PlanarArea &a, const PlanarArea &b) { return a.paths() == b.paths(); }

TEST(RoadAreasTest, CrossroadsHasKerbedSidewalksAndCrossings) {
    const RoadAreas areas = crossroads().areas();
    const RoadLayer &ground = areas.ground;
    EXPECT_FALSE(areas.elevated.has_value());
    for (const PlanarArea *area : {&ground.carriageway, &ground.sidewalks, &ground.crossings, &ground.surface}) {
        expectValid(*area);
        EXPECT_FALSE(area->empty());
    }
    EXPECT_TRUE(ground.carriageway.contains({0.0, 0.0}));
    EXPECT_TRUE(ground.sidewalks.contains({20.0, 5.0}));
    // The sidewalks' opening may leave slivers over the carriageway, no more.
    EXPECT_LT(ground.sidewalks.intersect(ground.carriageway).area(), 0.01);
    // The kerb fillet rounds the corner between two arms into the carriageway.
    EXPECT_TRUE(ground.carriageway.contains({4.5, 4.5}));

    f64 styled = 0.0;
    for (const auto &[style, area] : ground.styles) {
        styled += area.area();
    }
    EXPECT_NEAR(styled, ground.carriageway.area(), 1e-3);
    EXPECT_EQ(ground.styles.front().first, RoadStyle::MAJOR);
    EXPECT_TRUE(ground.styles.front().second.contains({0.0, 0.0}));

    usize kerbs = 0;
    usize dashes = 0;
    for (const RoadAreaLine &road_line : ground.lines) {
        kerbs += road_line.kind == (RoadAreaLineKind::KERB | RoadAreaLineKind::RAISED) ? 1 : 0;
        dashes += road_line.kind == RoadAreaLineKind::DASHED ? 1 : 0;
    }
    EXPECT_GT(kerbs, 0U);
    EXPECT_EQ(dashes, 4U);
}

TEST(RoadAreasTest, WindowsOnThreadsMatchTheWholeNetworkInside) {
    const RoadPlan plan = crossroads();
    const RoadAreas whole = plan.areas();
    std::vector<std::array<Point2, 2>> windows;
    for (i32 x = -2; x < 2; ++x) {
        for (i32 y = -2; y < 2; ++y) {
            windows.push_back({Point2{x * 30.0, y * 30.0}, Point2{x * 30.0 + 30.0, y * 30.0 + 30.0}});
        }
    }
    const std::vector<RoadAreas> found = plan.areas(windows);
    ASSERT_EQ(found.size(), windows.size());
    for (usize w = 0; w < windows.size(); ++w) {
        // Every way is within the margin of every window here, so each is the whole network's.
        EXPECT_TRUE(same(found[w].ground.carriageway, whole.ground.carriageway));
        EXPECT_TRUE(same(found[w].ground.sidewalks, whole.ground.sidewalks));
        EXPECT_TRUE(same(found[w].ground.crossings, whole.ground.crossings));
        EXPECT_EQ(found[w].ground.lines.size(), whole.ground.lines.size());
    }
    const std::vector<RoadAreas> far = plan.areas({{Point2{500.0, 500.0}, Point2{530.0, 530.0}}});
    EXPECT_TRUE(far.front().ground.ways.empty());
    EXPECT_TRUE(far.front().ground.carriageway.empty());
}

TEST(RoadAreasTest, ALongSpanStandsOnPiersInsideItsDeck) {
    RoadWay span = way({0.0, 0.0}, {80.0, 0.0}, RoadStyle::MINOR);
    span.span = true;
    const RoadAreas areas = RoadPlan::of({span}, {}, {}).unwrap().areas();
    const RoadLayer &ground = areas.ground;
    expectValid(ground.decks);
    EXPECT_TRUE(ground.decks.contains({40.0, 0.0}));
    usize piers = 0;
    for (const RoadAreaLine &road_line : ground.lines) {
        if (road_line.kind == RoadAreaLineKind::PIER) {
            ++piers;
            EXPECT_TRUE(ground.decks.contains(road_line.points.front()));
        }
    }
    EXPECT_EQ(piers, 5U);
}

TEST(RoadAreasTest, ADeckOverARoadIsALayerOfItsOwn) {
    RoadWay street = way({0.0, -40.0}, {0.0, 40.0}, RoadStyle::MINOR);
    RoadWay ramp = way({-80.0, 0.0}, {-30.0, 0.0}, RoadStyle::MINOR);
    RoadWay deck = way({-30.0, 0.0}, {30.0, 0.0}, RoadStyle::MINOR);
    deck.span = true;
    deck.elevated = true;
    const RoadAreas areas = RoadPlan::of({street, ramp, deck}, {}, {}).unwrap().areas();
    ASSERT_TRUE(areas.elevated.has_value());
    const RoadLayer &decks = areas.elevated.unwrap();
    EXPECT_EQ(decks.ways, std::vector<usize>{2});
    EXPECT_TRUE(decks.decks.contains({0.0, 0.0}));
    EXPECT_TRUE(areas.ground.carriageway.contains({0.0, 0.0}));
    EXPECT_FALSE(areas.ground.carriageway.contains({10.0, 0.0}));
    bool abutment = false;
    for (const RoadAreaLine &road_line : decks.lines) {
        abutment = abutment || (road_line.kind & ~RoadAreaLineKind::RAISED) == RoadAreaLineKind::ABUTMENT;
    }
    EXPECT_TRUE(abutment);
}

TEST(RoadAreasTest, ArmsMustLeaveAPointOfTheirWay) {
    RoadJunction junction{{0.0, 0.0}, {RoadArm{3, 0, 1, {1.0, 0.0}, 10.0}}};
    EXPECT_TRUE(RoadPlan::of({way({0.0, 0.0}, {10.0, 0.0}, RoadStyle::MINOR)}, {junction}, {}).is_err());
    RoadWay single;
    single.points = {{0.0, 0.0}};
    EXPECT_TRUE(RoadPlan::of({single}, {}, {}).is_err());
}

} // namespace

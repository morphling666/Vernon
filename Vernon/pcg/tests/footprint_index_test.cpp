#include "pcg/layout/footprint_index.h"

#include <gtest/gtest.h>
#include <random>

using namespace vernon;
using namespace vernon::pcg;
using namespace vernon::pcg;

namespace {

constexpr f64 k_pi = 3.14159265358979323846;

Footprint disc(f64 x, f64 y, f64 radius) { return Footprint{{x, y}, radius, 0.0, none}; }

Footprint box(f64 x, f64 y, f64 yaw, f64 length, f64 width) {
    return Footprint{{x, y}, 0.1, yaw, std::array<f64, 2>{length, width}};
}

FootprintIndex bounded(u32 grid_size) {
    return FootprintIndex::build(std::array<Point2, 2>{Point2{0.0, 0.0}, Point2{100.0, 100.0}}, grid_size).unwrap();
}

TEST(FootprintIndexTest, OverlapIsOpen) {
    FootprintIndex index = bounded(8);
    index.insert(disc(10.0, 10.0, 1.0));
    EXPECT_FALSE(index.overlapsAny(disc(12.0, 10.0, 1.0)));
    EXPECT_TRUE(index.overlapsAny(disc(11.9, 10.0, 1.0)));

    index.insert(box(50.0, 50.0, 0.0, 4.0, 2.0));
    EXPECT_FALSE(index.overlapsAny(box(54.0, 50.0, 0.0, 4.0, 2.0)));
    EXPECT_TRUE(index.overlapsAny(box(53.9, 50.0, 0.0, 4.0, 2.0)));
    EXPECT_TRUE(index.overlapsAny(disc(51.6, 50.0, 0.5)));

    // Turned a quarter, the 4 x 2 box reaches 1 m along x, not 2 m.
    FootprintIndex turned = bounded(8);
    turned.insert(box(50.0, 50.0, 0.5 * k_pi, 4.0, 2.0));
    EXPECT_FALSE(turned.overlapsAny(disc(51.6, 50.0, 0.5)));
    EXPECT_TRUE(turned.overlapsAny(disc(50.0, 51.6, 0.5)));
}

TEST(FootprintIndexTest, GridsAgreeWithOneCell) {
    std::mt19937 rng(5);
    std::uniform_real_distribution<f64> coord(-10.0, 110.0);
    std::uniform_real_distribution<f64> unit(0.0, 1.0);
    const auto random = [&] {
        if (unit(rng) < 0.5) {
            return disc(coord(rng), coord(rng), 0.3 + unit(rng) * 6.0);
        }
        return box(coord(rng), coord(rng), (unit(rng) - 0.5) * 2.0 * k_pi, 0.5 + unit(rng) * 12.0,
                   0.5 + unit(rng) * 12.0);
    };
    FootprintIndex reference = bounded(1);
    FootprintIndex fine = bounded(16);
    FootprintIndex unbounded = FootprintIndex::build(none, 1).unwrap();
    for (u32 i = 0; i < 400; ++i) {
        const Footprint footprint = random();
        EXPECT_EQ(reference.insert(footprint), i);
        fine.insert(footprint);
        unbounded.insert(footprint);
    }
    ASSERT_TRUE(fine.validate().is_ok()) << fine.validate().unwrap_err();
    ASSERT_TRUE(unbounded.validate().is_ok()) << unbounded.validate().unwrap_err();
    EXPECT_EQ(fine.size(), 400U);
    u32 hits = 0;
    for (u32 q = 0; q < 1000; ++q) {
        const Footprint candidate = random();
        const std::vector<u32> expected = reference.overlapping(candidate);
        EXPECT_EQ(fine.overlapping(candidate), expected);
        EXPECT_EQ(unbounded.overlapping(candidate), expected);
        EXPECT_EQ(fine.overlapsAny(candidate), !expected.empty());
        hits += expected.empty() ? 0 : 1;
    }
    EXPECT_GT(hits, 100U);
}

TEST(FootprintIndexTest, RejectsBadGrids) {
    EXPECT_TRUE(FootprintIndex::build(none, 0).is_err());
    EXPECT_TRUE(FootprintIndex::build(std::array<Point2, 2>{Point2{1.0, 0.0}, Point2{0.0, 1.0}}, 4).is_err());
}

} // namespace

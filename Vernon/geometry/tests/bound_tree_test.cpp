#include "geometry/common/bound_tree.hpp"
#include <gtest/gtest.h>

#include <random>

using namespace vernon;
using namespace vernon::geometry;

namespace {

std::vector<AxisAlignedBound3f> randomBoxes(std::mt19937 &random, usize count, float spread) {
    std::uniform_real_distribution<float> place(-spread, spread);
    std::uniform_real_distribution<float> extent(0.01f, 1.5f);
    std::vector<AxisAlignedBound3f> boxes;
    for (usize i = 0; i < count; ++i) {
        boxes.push_back(
            AxisAlignedBound3f::fromCenter(Eigen::Vector3f(place(random), place(random), place(random)),
                                           Eigen::Vector3f(extent(random), extent(random), extent(random))));
    }
    return boxes;
}

std::vector<u32> queried(const BoundTree3f &tree, const AxisAlignedBound3f &box) {
    std::vector<u32> found;
    tree.query(box, [&](u32 item) { found.push_back(item); });
    std::sort(found.begin(), found.end());
    return found;
}

std::vector<u32> bruteForce(const std::vector<AxisAlignedBound3f> &boxes, const AxisAlignedBound3f &box) {
    std::vector<u32> found;
    for (u32 i = 0; i < boxes.size(); ++i) {
        if ((boxes[i].minVertex().array() <= box.maxVertex().array()).all() &&
            (box.minVertex().array() <= boxes[i].maxVertex().array()).all()) {
            found.push_back(i);
        }
    }
    return found;
}

} // namespace

TEST(BoundTreeTest, EmptyTreeFindsNothing) {
    const BoundTree3f tree{std::vector<AxisAlignedBound3f>{}};
    EXPECT_TRUE(tree.empty());
    EXPECT_TRUE(tree.validate().is_ok());
    EXPECT_TRUE(
        queried(tree, AxisAlignedBound3f::fromCenter(Eigen::Vector3f::Zero(), Eigen::Vector3f::Ones())).empty());
}

TEST(BoundTreeTest, QueriesMatchTheBruteForceOverlaps) {
    std::mt19937 random(3);
    const std::vector<AxisAlignedBound3f> boxes = randomBoxes(random, 2000, 40);
    const BoundTree3f tree(boxes);
    ASSERT_EQ(tree.size(), boxes.size());
    const auto valid = tree.validate();
    ASSERT_TRUE(valid.is_ok()) << valid.unwrap_err();
    for (const AxisAlignedBound3f &box : boxes) {
        EXPECT_TRUE(tree.root().contains(box));
    }
    for (const AxisAlignedBound3f &box : randomBoxes(random, 200, 45)) {
        EXPECT_EQ(queried(tree, box), bruteForce(boxes, box));
    }
}

TEST(BoundTreeTest, NearestMatchesTheBruteForceMinimum) {
    std::mt19937 random(5);
    const std::vector<AxisAlignedBound3f> boxes = randomBoxes(random, 2000, 40);
    const BoundTree3f tree(boxes);
    // a box's center lies no nearer than the box, as `nearest` requires
    const auto centerDistance = [&](const Eigen::Vector3f &point, u32 item) {
        return (point - boxes[item].center()).squaredNorm();
    };
    std::uniform_real_distribution<float> place(-50, 50);
    for (int i = 0; i < 200; ++i) {
        const Eigen::Vector3f point(place(random), place(random), place(random));
        float expected = std::numeric_limits<float>::infinity();
        for (u32 item = 0; item < boxes.size(); ++item) {
            expected = std::min(expected, centerDistance(point, item));
        }
        EXPECT_EQ(tree.nearest(point, [&](u32 item) { return centerDistance(point, item); }), expected);
    }
    EXPECT_EQ(BoundTree3f{}.nearest(Eigen::Vector3f::Zero(), [](u32) { return 0.0f; }),
              std::numeric_limits<float>::infinity());
}

TEST(BoundTreeTest, TouchingBoundsCount) {
    const std::vector<AxisAlignedBound3f> boxes{AxisAlignedBound3f(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 1)),
                                                AxisAlignedBound3f(Eigen::Vector3f(2, 0, 0), Eigen::Vector3f(3, 1, 1))};
    const BoundTree3f tree(boxes);
    EXPECT_EQ(queried(tree, AxisAlignedBound3f(Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(2, 1, 1))),
              (std::vector<u32>{0, 1}));
}

TEST(BoundTreeTest, CoincidentAndFlatBoundsStillSplit) {
    // every centroid equal, then every centroid on one line: the split must still bound the depth
    std::vector<AxisAlignedBound3f> boxes(1000, AxisAlignedBound3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::Ones()));
    for (int i = 0; i < 1000; ++i) {
        const auto x = static_cast<float>(i);
        boxes.emplace_back(Eigen::Vector3f(x, 5, 5), Eigen::Vector3f(x, 5, 5));
    }
    const BoundTree3f tree(boxes);
    const auto valid = tree.validate();
    ASSERT_TRUE(valid.is_ok()) << valid.unwrap_err();
    EXPECT_EQ(queried(tree, AxisAlignedBound3f(Eigen::Vector3f(500, 5, 5), Eigen::Vector3f(500, 5, 5))).size(), 1U);
    EXPECT_EQ(
        queried(tree, AxisAlignedBound3f(Eigen::Vector3f(0.5f, 0.5f, 0.5f), Eigen::Vector3f(0.6f, 0.6f, 0.6f))).size(),
        1000U);
}

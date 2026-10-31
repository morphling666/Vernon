#include "editor/viewport.h"

#include "editor/selection.h"
#include "testing/viewport_scene.h"

#include <gtest/gtest.h>

#include <vector>

namespace vernon {
namespace {

using EditorViewportTest = ViewportSceneTest<EditorViewport>;

TEST_F(EditorViewportTest, OutlinesOnlyTheSelectedEntities) {
    const cv::Mat plain = display();
    select(world_, {left_});
    const cv::Mat outlined = display();

    cv::Mat difference;
    cv::absdiff(outlined, plain, difference);
    cv::Mat changed;
    cv::reduce(difference.reshape(1, static_cast<int>(size * size)), changed, 1, cv::REDUCE_MAX);
    changed = changed.reshape(1, static_cast<int>(size));
    usize outline = 0;
    for (u32 row = 0; row < size; ++row) {
        for (u32 column = 0; column < size; ++column) {
            if (changed.at<u8>(static_cast<int>(row), static_cast<int>(column)) != 0) {
                ++outline;
                EXPECT_LT(column, center) << row << "," << column;
            }
        }
    }
    EXPECT_GT(outline, 0U);
    EXPECT_EQ(pick(center - offset, center), left_);

    select(world_, {});
    EXPECT_FALSE(world_.has<Selected>(left_));
    cv::Mat cleared;
    cv::absdiff(display(), plain, cleared);
    EXPECT_EQ(cv::countNonZero(cleared.reshape(1)), 0);
}

TEST_F(EditorViewportTest, DestroyedEntitiesLeaveTheSelectionWithTheEntitiesTheyOwn) {
    const world::Entity parent = addPlane({0.0, 0.0, 3.0});
    const world::Entity child = addPlane({0.0, 0.0, 1.0}, parent);
    select(world_, {child, right_});
    addToSelection(world_, left_);
    addToSelection(world_, child);
    EXPECT_EQ(selection(world_), (std::vector<world::Entity>{right_, left_, child}));
    render();

    ASSERT_TRUE(world_.destroy(parent));
    EXPECT_EQ(selection(world_), (std::vector<world::Entity>{right_, left_}));
    ASSERT_TRUE(world_.destroy(left_));
    EXPECT_EQ(selection(world_), std::vector<world::Entity>{right_});
    addToSelection(world_, left_);
    EXPECT_EQ(selection(world_), std::vector<world::Entity>{right_});
    render();
}

} // namespace
} // namespace vernon

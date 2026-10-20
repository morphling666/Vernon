#include "editor/viewport.h"

#include "tests/viewport_scene.h"

#include <gtest/gtest.h>

#include <memory>
#include <vector>

namespace vernon {
namespace {

using EditorViewportTest = ViewportSceneTest<EditorViewport>;

TEST_F(EditorViewportTest, OutlinesOnlyTheSelectedObjects) {
    const cv::Mat plain = display();
    viewport_->setSelection({left_});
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

    viewport_->setSelection({});
    cv::Mat cleared;
    cv::absdiff(display(), plain, cleared);
    EXPECT_EQ(cv::countNonZero(cleared.reshape(1)), 0);
}

TEST_F(EditorViewportTest, RemovedObjectsLeaveTheSelectionWithTheirDescendants) {
    const std::shared_ptr<Object> parent = plane({0.0F, 0.0F, 3.0F});
    const std::shared_ptr<Object> child = plane({0.0F, 0.0F, 1.0F});
    parent->packIntoGroup(child.get());
    scene_.addObject(parent, false);
    viewport_->setSelection({child.get(), right_});
    viewport_->addToSelection(left_);
    viewport_->addToSelection(child.get());
    EXPECT_EQ(viewport_->selection(), (std::vector<Object *>{right_, left_, child.get()}));
    render();

    scene_.removeObject(parent.get(), false);
    EXPECT_EQ(viewport_->selection(), (std::vector<Object *>{right_, left_}));
    scene_.removeObject(left_, false);
    EXPECT_EQ(viewport_->selection(), std::vector<Object *>{right_});
    render();
}

} // namespace
} // namespace vernon

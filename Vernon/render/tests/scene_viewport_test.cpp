#include "scene/scene_viewport.h"

#include "tests/viewport_scene.h"

#include <gtest/gtest.h>

#include <array>

namespace vernon {
namespace {

using SceneViewportTest = ViewportSceneTest<SceneViewport>;

TEST_F(SceneViewportTest, PicksTheObjectDrawnAtAPixel) {
    EXPECT_EQ(pick(center - offset, center), nullptr);
    render();
    EXPECT_EQ(pick(center - offset, center), left_);
    EXPECT_EQ(pick(center + offset, center), right_);
    EXPECT_EQ(pick(center, center), nullptr);
    EXPECT_EQ(pick(size, center), nullptr);
}

TEST_F(SceneViewportTest, ResizingRendersAtTheNewExtent) {
    render();
    ASSERT_TRUE(viewport_->resize({32, 48}));
    EXPECT_EQ(viewport_->extent(), (std::array<u32, 2>{32, 48}));
    EXPECT_EQ(viewport_->display().descriptor().size, (std::array<u32, 2>{32, 48}));
    EXPECT_EQ(pick(8, 24), nullptr);
    render();
    // The camera keeps its aspect, so the view stretches over the new extent.
    EXPECT_EQ(pick(8, 24), left_);
    EXPECT_EQ(pick(24, 24), right_);
    EXPECT_EQ(pick(16, 24), nullptr);
}
} // namespace
} // namespace vernon

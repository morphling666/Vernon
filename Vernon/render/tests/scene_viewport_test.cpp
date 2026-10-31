#include "scene/scene_viewport.h"

#include "testing/viewport_scene.h"

#include <gtest/gtest.h>

#include <array>

namespace vernon {
namespace {

using SceneViewportTest = ViewportSceneTest<SceneViewport>;

TEST_F(SceneViewportTest, PicksTheEntityDrawnAtAPixel) {
    EXPECT_EQ(pick(center - offset, center), world::Entity{});
    render();
    EXPECT_EQ(pick(center - offset, center), left_);
    EXPECT_EQ(pick(center + offset, center), right_);
    EXPECT_EQ(pick(center, center), world::Entity{});
    EXPECT_EQ(pick(size, center), world::Entity{});

    ASSERT_TRUE(world_.destroy(left_));
    render();
    EXPECT_EQ(pick(center - offset, center), world::Entity{});
}

TEST_F(SceneViewportTest, RendersOnlyFromAPlacedCamera) {
    ASSERT_TRUE(world_.remove<ParentFromLocal>(camera_));
    EXPECT_FALSE(viewport_->render(world_, camera_));
    EXPECT_FALSE(viewport_->render(world_, left_));
}

TEST_F(SceneViewportTest, ResizingRendersAtTheNewExtent) {
    render();
    ASSERT_TRUE(viewport_->resize({32, 48}));
    EXPECT_EQ(viewport_->extent(), (std::array<u32, 2>{32, 48}));
    EXPECT_EQ(viewport_->display().descriptor().size, (std::array<u32, 2>{32, 48}));
    EXPECT_EQ(pick(8, 24), world::Entity{});
    render();
    // The camera takes the display's aspect: the vertical field of view stays and the horizontal one narrows.
    EXPECT_EQ(pick(8, 24), left_);
    EXPECT_EQ(pick(24, 24), right_);
    EXPECT_EQ(pick(16, 24), world::Entity{});
    EXPECT_EQ(pick(1, 24), left_);
}

} // namespace
} // namespace vernon

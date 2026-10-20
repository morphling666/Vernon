#include "editor/transform_gizmo.h"

#include "imgui.h"

#include "ImGuizmo.h"

#include <gtest/gtest.h>

#include <memory>

namespace vernon {
namespace {

constexpr float view_size = 512.0F;

std::shared_ptr<Object> objectAt(const Eigen::Vector3f &position) {
    auto object = std::make_shared<Object>();
    object->translate(position);
    return object;
}

TEST(TransformObjectsTest, OnlyObjectsOutsideOtherSelectedObjectsMoveAndTheirDescendantsFollow) {
    const auto parent = objectAt({1.0F, 0.0F, 0.0F});
    const auto child = objectAt({0.0F, 1.0F, 0.0F});
    parent->packIntoGroup(child.get());
    const auto other = objectAt({0.0F, 0.0F, 5.0F});
    const Eigen::Isometry3f motion = Eigen::Translation3f(2.0F, 0.0F, 0.0F) *
                                     Eigen::AngleAxisf(static_cast<float>(M_PI / 2), Eigen::Vector3f::UnitZ());

    moveObjects({child.get(), parent.get(), other.get()}, motion);
    EXPECT_TRUE(parent->worldOrigin().isApprox(Eigen::Vector3f(2.0F, 1.0F, 0.0F)));
    EXPECT_TRUE(child->worldOrigin().isApprox(Eigen::Vector3f(1.0F, 1.0F, 0.0F)));
    EXPECT_TRUE(other->worldOrigin().isApprox(Eigen::Vector3f(2.0F, 0.0F, 5.0F)));
    EXPECT_TRUE(child->worldAxis().isApprox(motion.rotation()));
    EXPECT_TRUE(child->relativeOrigin().isApprox(Eigen::Vector3f(0.0F, 1.0F, 0.0F)));
}

TEST(TransformObjectsTest, ScalingMultipliesTheLocalScaleAndDescendantsFollow) {
    const auto parent = objectAt(Eigen::Vector3f::Zero());
    parent->setLocalScale({2.0F, 1.0F, 1.0F});
    const auto child = objectAt({1.0F, 0.0F, 0.0F});
    parent->packIntoGroup(child.get());
    ASSERT_TRUE(child->worldOrigin().isApprox(Eigen::Vector3f(2.0F, 0.0F, 0.0F)));

    scaleObjects({parent.get(), child.get()}, {3.0F, 1.0F, 1.0F});
    EXPECT_TRUE(parent->localScale().isApprox(Eigen::Vector3f(6.0F, 1.0F, 1.0F)));
    EXPECT_TRUE(child->localScale().isApprox(Eigen::Vector3f::Ones()));
    EXPECT_TRUE(child->worldOrigin().isApprox(Eigen::Vector3f(6.0F, 0.0F, 0.0F)));
}

/// A headless ImGui context showing a 512 px view of the origin from 10 m up the z axis, with +x to the right.
class TransformGizmoTest : public testing::Test {
protected:
    void SetUp() override {
        previous_ = ImGui::GetCurrentContext();
        context_ = ImGui::CreateContext();
        ImGui::SetCurrentContext(context_);
        ImGuiIO &io = ImGui::GetIO();
        io.DisplaySize = ImVec2(view_size, view_size);
        io.DeltaTime = 1.0F / 60.0F;
        io.IniFilename = nullptr;
        io.ConfigInputTrickleEventQueue = false;
        io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;

        PerspCameraParam param;
        param.eye = Eigen::Vector3f(0.0F, 0.0F, 10.0F);
        param.focus = Eigen::Vector3f::Zero();
        param.width = view_size;
        param.height = view_size;
        camera_ = std::make_unique<PerspectiveCamera>(param, Eigen::Vector3f::UnitY());
    }

    void TearDown() override {
        ImGui::DestroyContext(context_);
        ImGui::SetCurrentContext(previous_);
    }

    /// One ImGui frame with the mouse at `mouse` and the left button `down`, showing the gizmo of `selection`.
    void frame(const std::vector<Object *> &selection, const ImVec2 &mouse, bool down) {
        ImGuiIO &io = ImGui::GetIO();
        io.AddMousePosEvent(mouse.x, mouse.y);
        io.AddMouseButtonEvent(ImGuiMouseButton_Left, down);
        ImGui::NewFrame();
        ImGuizmo::BeginFrame();
        ImGui::SetNextWindowPos(ImVec2(0.0F, 0.0F));
        ImGui::SetNextWindowSize(io.DisplaySize);
        ImGui::Begin("view", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove);
        gizmo_.manipulate(*camera_, selection,
                          Eigen::AlignedBox2f(Eigen::Vector2f::Zero(), Eigen::Vector2f::Constant(view_size)));
        ImGui::End();
        ImGui::Render();
    }

    ImGuiContext *previous_{nullptr};
    ImGuiContext *context_{nullptr};
    std::unique_ptr<PerspectiveCamera> camera_;
    TransformGizmo gizmo_;
};

TEST_F(TransformGizmoTest, DraggingTheXHandleMovesTheSelectionAlongX) {
    const auto object = objectAt(Eigen::Vector3f::Zero());
    const std::vector<Object *> selection{object.get()};
    // On the x arrow, which starts a tenth of the gizmo's length off its center.
    const ImVec2 handle(view_size / 2 + 15.0F, view_size / 2);

    const ImVec2 away(20.0F, 20.0F);
    for (int warmup = 0; warmup < 3; ++warmup) {
        frame(selection, away, false);
    }
    EXPECT_FALSE(TransformGizmo::holdsMouse());
    for (int hover = 0; hover < 2; ++hover) {
        frame(selection, handle, false);
    }
    EXPECT_TRUE(TransformGizmo::holdsMouse());

    frame(selection, handle, true);
    frame(selection, ImVec2(handle.x + 100.0F, handle.y + 40.0F), true);
    EXPECT_TRUE(TransformGizmo::holdsMouse());
    frame(selection, ImVec2(handle.x + 100.0F, handle.y + 40.0F), false);

    EXPECT_GT(object->worldOrigin().x(), 0.5F);
    EXPECT_NEAR(object->worldOrigin().y(), 0.0F, 1.0e-5F);
    EXPECT_NEAR(object->worldOrigin().z(), 0.0F, 1.0e-5F);
}

TEST_F(TransformGizmoTest, WithoutASelectionItNeverHoldsTheMouse) {
    const ImVec2 center(view_size / 2, view_size / 2);
    for (int hover = 0; hover < 3; ++hover) {
        frame({}, center, false);
    }
    EXPECT_FALSE(TransformGizmo::holdsMouse());
}

} // namespace
} // namespace vernon

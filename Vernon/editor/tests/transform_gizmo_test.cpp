#include "editor/transform_gizmo.h"

#include "model/import/imported_scene.h"
#include "scene/camera.h"
#include "scene/render_components.h"

#include "imgui.h"

#include "ImGuizmo.h"

#include <gtest/gtest.h>

namespace vernon {
namespace {

using Rigid = utils::RigidTransform<f64, 3>;

constexpr float view_size = 512.0F;

class TransformEntitiesTest : public testing::Test {
protected:
    void SetUp() override { world_.addDerivation<TransformHierarchy>(); }

    world::Entity at(const Eigen::Vector3d &position, world::Entity parent = {}) {
        return spawnPart(world_, "part", parent, Rigid::from({}, position).unwrap());
    }

    Eigen::Matrix4d worldFromLocal(world::Entity entity) const {
        return utils::matrix(world_.get<WorldFromLocal>(entity).expect("placed").get().transform);
    }

    const SpaceTransform &parentFromLocal(world::Entity entity) const {
        return world_.get<ParentFromLocal>(entity).expect("placed").get().transform;
    }

    world::World world_;
};

TEST_F(TransformEntitiesTest, OnlyEntitiesOutsideOtherSelectedEntitiesMoveAndTheEntitiesInThemFollow) {
    const world::Entity parent = at({1.0, 0.0, 0.0});
    const world::Entity child = at({0.0, 1.0, 0.0}, parent);
    const world::Entity other = at({0.0, 0.0, 5.0});
    const Rigid motion = Rigid::from(utils::Rotation<f64, 3>::from(
                                         Eigen::AngleAxisd(EIGEN_PI / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix())
                                         .unwrap(),
                                     Eigen::Vector3d(2.0, 0.0, 0.0))
                             .unwrap();

    moveEntities(world_, {child, parent, other}, motion);
    EXPECT_TRUE(worldFromLocal(parent).col(3).head<3>().isApprox(Eigen::Vector3d(2.0, 1.0, 0.0)));
    EXPECT_TRUE(worldFromLocal(child).col(3).head<3>().isApprox(Eigen::Vector3d(1.0, 1.0, 0.0)));
    EXPECT_TRUE(worldFromLocal(other).col(3).head<3>().isApprox(Eigen::Vector3d(2.0, 0.0, 5.0)));
    EXPECT_TRUE((worldFromLocal(child).topLeftCorner<3, 3>().isApprox(motion.rotation().matrix())));
    const auto child_local = transformAs<Rigid>(parentFromLocal(child));
    ASSERT_TRUE(child_local) << "moving keeps a rigid transform rigid";
    EXPECT_TRUE(child_local->get().translation().isApprox(Eigen::Vector3d(0.0, 1.0, 0.0)));
}

TEST_F(TransformEntitiesTest, AnEntityInAMovedParentsSpaceMovesAloneWhenItsParentIsNotSelected) {
    const world::Entity parent = at({1.0, 0.0, 0.0});
    const world::Entity child = at({0.0, 1.0, 0.0}, parent);
    moveEntities(world_, {child}, Rigid::from({}, Eigen::Vector3d(0.0, 0.0, 3.0)).unwrap());
    EXPECT_TRUE(worldFromLocal(parent).col(3).head<3>().isApprox(Eigen::Vector3d(1.0, 0.0, 0.0)));
    EXPECT_TRUE(worldFromLocal(child).col(3).head<3>().isApprox(Eigen::Vector3d(1.0, 1.0, 3.0)));
    EXPECT_EQ(world_.get<ParentFromLocal>(child).expect("placed").get().parent, parent);
}

TEST_F(TransformEntitiesTest, ScalingMultipliesTheLocalScaleAndTheEntitiesInItFollow) {
    const world::Entity parent = at(Eigen::Vector3d::Zero());
    scaleEntities(world_, {parent}, {2.0, 1.0, 1.0});
    const world::Entity child = at({1.0, 0.0, 0.0}, parent);
    ASSERT_TRUE(worldFromLocal(child).col(3).head<3>().isApprox(Eigen::Vector3d(2.0, 0.0, 0.0)));

    scaleEntities(world_, {parent, child}, {3.0, 1.0, 1.0});
    const auto scale = transformAs<utils::VectorScaleTransform<f64, 3>>(parentFromLocal(parent));
    ASSERT_TRUE(scale) << "scaling twice stays a vector-scale transform";
    EXPECT_TRUE(scale->get().scale().isApprox(Eigen::Vector3d(6.0, 1.0, 1.0)));
    EXPECT_TRUE(std::holds_alternative<Rigid>(parentFromLocal(child)));
    EXPECT_TRUE(worldFromLocal(child).col(3).head<3>().isApprox(Eigen::Vector3d(6.0, 0.0, 0.0)));

    for (const Eigen::Vector3d &factors : {Eigen::Vector3d(0.0, 1.0, 1.0), Eigen::Vector3d(-1.0, 1.0, 1.0)}) {
        scaleEntities(world_, {parent}, factors);
        EXPECT_TRUE((transformAs<utils::VectorScaleTransform<f64, 3>>(parentFromLocal(parent))
                         ->get()
                         .scale()
                         .isApprox(Eigen::Vector3d(6.0, 1.0, 1.0))))
            << "a factor that is not positive leaves the scale: " << factors.transpose();
    }
}

/// A headless ImGui context showing a 512 px view of the origin from 10 m up the z axis, with +x to the right.
class TransformGizmoTest : public TransformEntitiesTest {
protected:
    void SetUp() override {
        TransformEntitiesTest::SetUp();
        previous_ = ImGui::GetCurrentContext();
        context_ = ImGui::CreateContext();
        ImGui::SetCurrentContext(context_);
        ImGuiIO &io = ImGui::GetIO();
        io.DisplaySize = ImVec2(view_size, view_size);
        io.DeltaTime = 1.0F / 60.0F;
        io.IniFilename = nullptr;
        io.ConfigInputTrickleEventQueue = false;
        io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;

        camera_ =
            spawnPart(world_, "camera", {},
                      Camera::lookAt(Eigen::Vector3d(0.0, 0.0, 10.0), Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitY())
                          .unwrap());
        world_.set(camera_, CameraLens{}).unwrap();
    }

    void TearDown() override {
        ImGui::DestroyContext(context_);
        ImGui::SetCurrentContext(previous_);
    }

    /// One ImGui frame with the mouse at `mouse` and the left button `down`, showing translation handles on `part`, if
    /// any, and moving it by their drag.
    void frame(Option<world::Entity> part, const ImVec2 &mouse, bool down) {
        ImGuiIO &io = ImGui::GetIO();
        io.AddMousePosEvent(mouse.x, mouse.y);
        io.AddMouseButtonEvent(ImGuiMouseButton_Left, down);
        ImGui::NewFrame();
        ImGuizmo::BeginFrame();
        ImGui::SetNextWindowPos(ImVec2(0.0F, 0.0F));
        ImGui::SetNextWindowSize(io.DisplaySize);
        ImGui::Begin("view", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove);
        if (part) {
            const Option<GizmoDrag> drag = manipulateGizmo(
                GizmoOperation::Translate, world_.get<WorldFromLocal>(*part).expect("placed").get().transform,
                Camera::cast(world_, camera_).unwrap().frameView(1.0),
                geometry::AxisAlignedBound2f(Eigen::Vector2f::Zero(), Eigen::Vector2f::Constant(view_size)));
            if (drag) {
                dragEntities(world_, {*part}, *drag);
            }
        }
        ImGui::End();
        ImGui::Render();
    }

    ImGuiContext *previous_{nullptr};
    ImGuiContext *context_{nullptr};
    world::Entity camera_;
};

TEST_F(TransformGizmoTest, DraggingTheXHandleMovesTheSelectionAlongX) {
    const world::Entity part = at(Eigen::Vector3d::Zero());
    // On the x arrow, which starts a tenth of the gizmo's length off its center.
    const ImVec2 handle(view_size / 2 + 15.0F, view_size / 2);

    const ImVec2 away(20.0F, 20.0F);
    for (int warmup = 0; warmup < 3; ++warmup) {
        frame(part, away, false);
    }
    EXPECT_FALSE(gizmoHoldsMouse());
    for (int hover = 0; hover < 2; ++hover) {
        frame(part, handle, false);
    }
    EXPECT_TRUE(gizmoHoldsMouse());

    frame(part, handle, true);
    frame(part, ImVec2(handle.x + 100.0F, handle.y + 40.0F), true);
    EXPECT_TRUE(gizmoHoldsMouse());
    frame(part, ImVec2(handle.x + 100.0F, handle.y + 40.0F), false);

    const Eigen::Vector3d origin = worldFromLocal(part).col(3).head<3>();
    EXPECT_GT(origin.x(), 0.5);
    EXPECT_NEAR(origin.y(), 0.0, 1.0e-5);
    EXPECT_NEAR(origin.z(), 0.0, 1.0e-5);
    EXPECT_TRUE((worldFromLocal(part).topLeftCorner<3, 3>().isApprox(Eigen::Matrix3d::Identity(), 1.0e-6)));
}

TEST_F(TransformGizmoTest, UndrawnItNeverHoldsTheMouse) {
    const ImVec2 center(view_size / 2, view_size / 2);
    for (int hover = 0; hover < 3; ++hover) {
        frame(none, center, false);
    }
    EXPECT_FALSE(gizmoHoldsMouse());
}

} // namespace
} // namespace vernon

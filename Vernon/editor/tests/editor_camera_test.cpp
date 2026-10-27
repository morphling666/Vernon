#include "editor/editor_camera.h"

#include "scene/transform_hierarchy.h"

#include <gtest/gtest.h>

namespace vernon {
namespace {

class EditorCameraTest : public testing::Test {
protected:
    void SetUp() override {
        world_.addDerivation<TransformHierarchy>();
        camera_ = EditorCamera::spawn(world_, "camera", eye_, focus_, Eigen::Vector3d::UnitZ()).unwrap().entity();
    }

    EditorCamera camera() { return EditorCamera::cast(world_, camera_).expect("an editor camera stays one"); }

    Eigen::Matrix4d pose() const {
        return utils::matrix(world_.get<WorldFromLocal>(camera_).expect("placed").get().transform);
    }
    Eigen::Vector3d eye() const { return pose().col(3).head<3>(); }
    /// Where the camera looks, at its focus distance.
    Eigen::Vector3d focus() { return eye() - (pose().col(2).head<3>() * camera().rig().focus_distance); }

    void expectLevel() const {
        EXPECT_NEAR(pose().col(0).head<3>().dot(Eigen::Vector3d::UnitZ()), 0.0, 1.0e-9) << "rows stay level";
        EXPECT_GT(pose().col(1).head<3>().dot(Eigen::Vector3d::UnitZ()), 0.0) << "the image stays upright";
    }

    const Eigen::Vector3d eye_{0.0, -6.0, 2.0};
    const Eigen::Vector3d focus_{0.0, 0.0, 1.0};
    const std::array<f64, 2> extent_{200.0, 100.0};
    world::World world_;
    world::Entity camera_;
};

TEST_F(EditorCameraTest, ASpawnedCameraLooksAtItsFocusUpright) {
    EXPECT_TRUE(eye().isApprox(eye_));
    EXPECT_TRUE(focus().isApprox(focus_));
    EXPECT_TRUE((-pose().col(2).head<3>()).isApprox((focus_ - eye_).normalized()));
    expectLevel();
    EXPECT_FALSE(EditorCamera::spawn(world_, "camera", eye_, eye_, Eigen::Vector3d::UnitZ()));
    EXPECT_FALSE(EditorCamera::spawn(world_, "camera", Eigen::Vector3d::UnitZ(), Eigen::Vector3d::Zero(),
                                     Eigen::Vector3d::UnitZ()));
}

TEST_F(EditorCameraTest, AnEditorCameraIsARiggedCameraInWorldSpace) {
    const auto rejection = [&] {
        auto cast = EditorCamera::cast(world_, camera_);
        return cast ? std::string() : std::move(cast).unwrap_err();
    };
    const world::Entity parent = world_.create();
    ASSERT_TRUE(world_.set(parent, ParentFromLocal{{}, utils::RigidTransform<f64, 3>{}}));
    const SpaceTransform pose = world_.get<ParentFromLocal>(camera_)->get().transform;
    ASSERT_TRUE(world_.set(camera_, ParentFromLocal{parent, pose}));
    EXPECT_NE(rejection().find("not placed in world space"), std::string::npos) << rejection();
    ASSERT_TRUE(world_.set(camera_, ParentFromLocal{{}, pose}));
    ASSERT_TRUE(EditorCamera::cast(world_, camera_)) << rejection();

    ASSERT_TRUE(world_.remove<CameraLens>(camera_));
    EXPECT_NE(rejection().find("has no vernon:CameraLens"), std::string::npos) << rejection();
    ASSERT_TRUE(world_.set(camera_, CameraLens{}));
    ASSERT_TRUE(world_.remove<CameraRig>(camera_));
    EXPECT_NE(rejection().find("has no " + world::typeName<CameraRig>()), std::string::npos) << rejection();
}

TEST_F(EditorCameraTest, FlyingMovesTheCameraAndItsFocusAlongItsAxes) {
    camera().fly({1.0, 0.0, 0.0});
    EXPECT_TRUE(eye().isApprox(eye_ + Eigen::Vector3d::UnitX()));
    EXPECT_TRUE(focus().isApprox(focus_ + Eigen::Vector3d::UnitX()));
}

TEST_F(EditorCameraTest, ShiftingMovesTheCameraAndItsFocusInWorldSpace) {
    const Eigen::Matrix3d view = pose().topLeftCorner(3, 3);
    camera().shift({0.5, 1.0, -0.25});
    EXPECT_TRUE(eye().isApprox(eye_ + Eigen::Vector3d(0.5, 1.0, -0.25)));
    EXPECT_TRUE(focus().isApprox(focus_ + Eigen::Vector3d(0.5, 1.0, -0.25)));
    const Eigen::Matrix3d shifted = pose().topLeftCorner(3, 3);
    EXPECT_TRUE(shifted.isApprox(view)) << "the view keeps its direction";
}

TEST_F(EditorCameraTest, LookingPutsTheCameraAtAnEyeFocusedOnAPoint) {
    const Eigen::Vector3d eye(-0.6, -0.9, 0.45);
    const Eigen::Vector3d focus(0.0, 0.0, 0.12);
    ASSERT_TRUE(camera().look(eye, focus));
    EXPECT_TRUE(this->eye().isApprox(eye));
    EXPECT_TRUE(this->focus().isApprox(focus));
    expectLevel();
    const Eigen::Matrix4d looking = pose();
    EXPECT_FALSE(camera().look(eye, eye));
    EXPECT_FALSE(camera().look(Eigen::Vector3d::UnitZ(), Eigen::Vector3d::Zero()));
    EXPECT_TRUE(pose().isApprox(looking)) << "a failed look leaves the camera";
}

TEST_F(EditorCameraTest, OrbitingKeepsTheFocusAndTheDistanceToIt) {
    camera().orbit({100.0, 50.0}, {140.0, 30.0}, extent_);
    EXPECT_TRUE(focus().isApprox(focus_));
    EXPECT_NEAR((eye() - focus_).norm(), (eye_ - focus_).norm(), 1.0e-9);
    EXPECT_GT((eye() - eye_).norm(), 0.1);
    expectLevel();
}

TEST_F(EditorCameraTest, OrbitingOverThePoleGoesOnUpsideDown) {
    // Each drag from the image's center to its top edge turns the view a quarter turn up.
    camera().orbit({100.0, 50.0}, {100.0, 0.0}, extent_);
    camera().orbit({100.0, 50.0}, {100.0, 0.0}, extent_);
    EXPECT_TRUE(focus().isApprox(focus_));
    EXPECT_TRUE(eye().isApprox(focus_ + (focus_ - eye_)));
    EXPECT_NEAR(pose().col(0).head<3>().dot(Eigen::Vector3d::UnitZ()), 0.0, 1.0e-9) << "rows stay level";
    EXPECT_LT(pose().col(1).head<3>().dot(Eigen::Vector3d::UnitZ()), 0.0) << "the image is upside down";
}

TEST_F(EditorCameraTest, CirclingTurnsTheCameraAboutItsFocusAlongUp) {
    camera().circle(0.5 * EIGEN_PI);
    EXPECT_TRUE(focus().isApprox(focus_));
    EXPECT_TRUE(eye().isApprox(Eigen::Vector3d(6.0, 0.0, 2.0))) << eye().transpose();
    expectLevel();
}

TEST_F(EditorCameraTest, TurningKeepsTheEyeAndTurnsTheView) {
    camera().turn({100.0, 50.0}, {140.0, 30.0}, extent_);
    EXPECT_TRUE(eye().isApprox(eye_));
    EXPECT_GT((focus() - focus_).norm(), 0.1);
    expectLevel();
    const Eigen::Matrix4d turned = pose();
    camera().turn({100.0, 50.0}, {100.0, 50.0}, extent_);
    EXPECT_TRUE(pose().isApprox(turned)) << "no drag turns nothing";
}

TEST_F(EditorCameraTest, DollyingApproachesTheFocusWithoutReachingIt) {
    const f64 distance = (eye_ - focus_).norm();
    camera().dolly(1.0);
    EXPECT_TRUE(focus().isApprox(focus_));
    EXPECT_NEAR((eye() - focus_).norm(), distance - 1.0, 1.0e-9);
    camera().dolly(distance);
    EXPECT_NEAR((eye() - focus_).norm(), distance - 1.0, 1.0e-9);
    camera().dolly(-2.0);
    EXPECT_NEAR((eye() - focus_).norm(), distance + 1.0, 1.0e-9);
}

} // namespace
} // namespace vernon

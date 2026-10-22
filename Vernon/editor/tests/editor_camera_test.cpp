#include "editor/editor_camera.h"

#include "scene/transform_hierarchy.h"

#include <gtest/gtest.h>

namespace vernon {
namespace {

class EditorCameraTest : public testing::Test {
protected:
    void SetUp() override {
        world_.addView<TransformHierarchy>();
        camera_ = spawnEditorCamera(world_, "camera", eye_, focus_, Eigen::Vector3d::UnitZ()).unwrap();
    }

    Eigen::Matrix4d pose() const {
        return utils::matrix(world_.get<WorldFromLocal>(camera_).expect("placed").get().transform);
    }
    Eigen::Vector3d eye() const { return pose().col(3).head<3>(); }
    /// Where the camera looks, at its focus distance.
    Eigen::Vector3d focus() const {
        return eye() - (pose().col(2).head<3>() * world_.get<CameraRig>(camera_).expect("a rig").get().focus_distance);
    }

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
    EXPECT_FALSE(spawnEditorCamera(world_, "camera", eye_, eye_, Eigen::Vector3d::UnitZ()));
    EXPECT_FALSE(spawnEditorCamera(world_, "camera", Eigen::Vector3d::UnitZ(), Eigen::Vector3d::Zero(),
                                   Eigen::Vector3d::UnitZ()));
}

TEST_F(EditorCameraTest, FlyingMovesTheCameraAndItsFocusAlongItsAxes) {
    flyCamera(world_, camera_, {1.0, 0.0, 0.0});
    EXPECT_TRUE(eye().isApprox(eye_ + Eigen::Vector3d::UnitX()));
    EXPECT_TRUE(focus().isApprox(focus_ + Eigen::Vector3d::UnitX()));
}

TEST_F(EditorCameraTest, OrbitingKeepsTheFocusAndTheDistanceToIt) {
    orbitCamera(world_, camera_, {100.0, 50.0}, {140.0, 30.0}, extent_);
    EXPECT_TRUE(focus().isApprox(focus_));
    EXPECT_NEAR((eye() - focus_).norm(), (eye_ - focus_).norm(), 1.0e-9);
    EXPECT_GT((eye() - eye_).norm(), 0.1);
    expectLevel();
}

TEST_F(EditorCameraTest, OrbitingOverThePoleGoesOnUpsideDown) {
    // Each drag from the image's center to its top edge turns the view a quarter turn up.
    orbitCamera(world_, camera_, {100.0, 50.0}, {100.0, 0.0}, extent_);
    orbitCamera(world_, camera_, {100.0, 50.0}, {100.0, 0.0}, extent_);
    EXPECT_TRUE(focus().isApprox(focus_));
    EXPECT_TRUE(eye().isApprox(focus_ + (focus_ - eye_)));
    EXPECT_NEAR(pose().col(0).head<3>().dot(Eigen::Vector3d::UnitZ()), 0.0, 1.0e-9) << "rows stay level";
    EXPECT_LT(pose().col(1).head<3>().dot(Eigen::Vector3d::UnitZ()), 0.0) << "the image is upside down";
}

TEST_F(EditorCameraTest, TurningKeepsTheEyeAndTurnsTheView) {
    turnCamera(world_, camera_, {100.0, 50.0}, {140.0, 30.0}, extent_);
    EXPECT_TRUE(eye().isApprox(eye_));
    EXPECT_GT((focus() - focus_).norm(), 0.1);
    expectLevel();
    const Eigen::Matrix4d turned = pose();
    turnCamera(world_, camera_, {100.0, 50.0}, {100.0, 50.0}, extent_);
    EXPECT_TRUE(pose().isApprox(turned)) << "no drag turns nothing";
}

TEST_F(EditorCameraTest, DollyingApproachesTheFocusWithoutReachingIt) {
    const f64 distance = (eye_ - focus_).norm();
    dollyCamera(world_, camera_, 1.0);
    EXPECT_TRUE(focus().isApprox(focus_));
    EXPECT_NEAR((eye() - focus_).norm(), distance - 1.0, 1.0e-9);
    dollyCamera(world_, camera_, distance);
    EXPECT_NEAR((eye() - focus_).norm(), distance - 1.0, 1.0e-9);
    dollyCamera(world_, camera_, -2.0);
    EXPECT_NEAR((eye() - focus_).norm(), distance + 1.0, 1.0e-9);
}

} // namespace
} // namespace vernon

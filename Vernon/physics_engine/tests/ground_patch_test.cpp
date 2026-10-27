#include "physics_engine/ground_patch.h"

#include "scene/transform_hierarchy.h"

#include <gtest/gtest.h>

using namespace vernon;

namespace {

/// A plane sloping up along x and y, a hundred meters up.
Result<f64, std::string> slope(const Eigen::Vector2d &point) { return Ok(100.0 + 0.1 * point.x() + 0.05 * point.y()); }

class GroundPatchTest : public testing::Test {
protected:
    void SetUp() override { world_.addDerivation<TransformHierarchy>(); }

    Eigen::Vector3d placed(const physics::GroundPatch &patch) const {
        return utils::matrix(world_.get<WorldFromLocal>(patch.entity()).expect("placed").get().transform)
            .col(3)
            .head<3>();
    }

    world::World world_;
};

} // namespace

TEST_F(GroundPatchTest, MatchesTheGroundAroundItsCenter) {
    const Eigen::Vector2d center(50.0, 20.0);
    auto patch = physics::GroundPatch::spawn(world_, slope, center);
    ASSERT_TRUE(patch) << patch.unwrap_err();
    for (const Eigen::Vector2d offset : {Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.33, -1.27),
                                         Eigen::Vector2d(-1.9, 1.95), Eigen::Vector2d(1.05, 0.5)}) {
        EXPECT_NEAR(patch.unwrap()->height(center + offset), slope(center + offset).unwrap(), 1e-4) << offset;
    }
    EXPECT_TRUE(placed(*patch.unwrap()).isApprox(Eigen::Vector3d(50.0, 20.0, slope(center).unwrap())));
    const auto collider = world_.get<physics::Collider>(patch.unwrap()->entity());
    ASSERT_TRUE(collider);
    EXPECT_NE(std::get_if<geometry::Heightmapf>(&collider->get().shape), nullptr);
}

TEST_F(GroundPatchTest, OffThePatchItsEdgeContinues) {
    auto patch = physics::GroundPatch::spawn(world_, slope, Eigen::Vector2d::Zero());
    ASSERT_TRUE(patch) << patch.unwrap_err();
    EXPECT_NEAR(patch.unwrap()->height(Eigen::Vector2d(5.0, 0.0)), slope(Eigen::Vector2d(2.0, 0.0)).unwrap(), 1e-4);
    EXPECT_NEAR(patch.unwrap()->height(Eigen::Vector2d(-1.0, -9.0)), slope(Eigen::Vector2d(-1.0, -2.0)).unwrap(), 1e-4);
}

TEST_F(GroundPatchTest, MovesUnderThePointItFollowsOnlyNearItsEdge) {
    auto spawned = physics::GroundPatch::spawn(world_, slope, Eigen::Vector2d::Zero());
    ASSERT_TRUE(spawned) << spawned.unwrap_err();
    physics::GroundPatch &patch = *spawned.unwrap();
    ASSERT_TRUE(patch.follow(Eigen::Vector2d(0.6, 0.6)));
    EXPECT_EQ(patch.center(), Eigen::Vector2d::Zero());
    ASSERT_TRUE(patch.follow(Eigen::Vector2d(3.0, -1.0)));
    EXPECT_EQ(patch.center(), Eigen::Vector2d(3.0, -1.0));
    EXPECT_TRUE(placed(patch).isApprox(Eigen::Vector3d(3.0, -1.0, slope(Eigen::Vector2d(3.0, -1.0)).unwrap())));
    EXPECT_NEAR(patch.height(Eigen::Vector2d(4.5, -2.5)), slope(Eigen::Vector2d(4.5, -2.5)).unwrap(), 1e-4);
}

TEST_F(GroundPatchTest, AFailedSampleLeavesThePatchWhereItWas) {
    const auto sampler = [](const Eigen::Vector2d &point) -> Result<f64, std::string> {
        if (point.x() > 10.0) {
            return Err(std::string("unknown ground"));
        }
        return slope(point);
    };
    auto spawned = physics::GroundPatch::spawn(world_, sampler, Eigen::Vector2d::Zero());
    ASSERT_TRUE(spawned) << spawned.unwrap_err();
    physics::GroundPatch &patch = *spawned.unwrap();
    const auto moved = patch.follow(Eigen::Vector2d(9.5, 0.0));
    ASSERT_FALSE(moved);
    EXPECT_NE(moved.unwrap_err().find("unknown ground"), std::string::npos) << moved.unwrap_err();
    EXPECT_EQ(patch.center(), Eigen::Vector2d::Zero());
    EXPECT_NEAR(patch.height(Eigen::Vector2d(1.0, 1.0)), slope(Eigen::Vector2d(1.0, 1.0)).unwrap(), 1e-4);
    EXPECT_FALSE(physics::GroundPatch::spawn(world_, sampler, Eigen::Vector2d(20.0, 0.0)));
}

TEST_F(GroundPatchTest, DestroyingThePatchDestroysItsEntity) {
    auto spawned = physics::GroundPatch::spawn(world_, slope, Eigen::Vector2d::Zero());
    ASSERT_TRUE(spawned) << spawned.unwrap_err();
    std::unique_ptr<physics::GroundPatch> patch = std::move(spawned).unwrap();
    const world::Entity entity = patch->entity();
    patch.reset();
    EXPECT_FALSE(world_.alive(entity));
}

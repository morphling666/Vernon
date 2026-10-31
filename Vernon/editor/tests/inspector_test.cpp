#include "editor/inspector.h"

#include "model/import/imported_scene.h"

#include <gtest/gtest.h>

namespace vernon {
namespace {

using Rigid = utils::RigidTransform<f64, 3>;
using Similarity = utils::SimilarityTransform<f64, 3>;
using VectorScale = utils::VectorScaleTransform<f64, 3>;

class InspectorTest : public testing::Test {
protected:
    void SetUp() override {
        world_.addDerivation<TransformHierarchy>();
        parent_ = spawnPart(world_, "parent", {}, Rigid::from({}, Eigen::Vector3d(0.0, 0.0, 1.0)).unwrap());
        part_ = spawnPart(world_, "part", parent_, Rigid::from({}, Eigen::Vector3d(1.0, 2.0, 3.0)).unwrap());
    }

    const SpaceTransform &parentFromLocal(world::Entity entity) const {
        return world_.get<ParentFromLocal>(entity).expect("placed").get().transform;
    }

    world::World world_;
    world::Entity parent_;
    world::Entity part_;
};

TEST_F(InspectorTest, FieldsRoundTripThroughTheNarrowestTransform) {
    TransformFields fields = transformFields(world_, part_).expect("a placed part has fields");
    EXPECT_EQ(fields.translation, Eigen::Vector3d(1.0, 2.0, 3.0));
    EXPECT_EQ(fields.scale, Eigen::Vector3d::Ones());
    EXPECT_TRUE(fields.rotation.isZero());

    fields.rotation = Eigen::Vector3d(0.0, 0.0, 90.0);
    ASSERT_TRUE(setTransformFields(world_, part_, fields));
    ASSERT_TRUE(std::holds_alternative<Rigid>(parentFromLocal(part_))) << "unit scales stay rigid";
    EXPECT_EQ(world_.get<ParentFromLocal>(part_).expect("placed").get().parent, parent_);
    // Yaw turns about z: local x points along the parent's y.
    const Eigen::Matrix4d world_from_part =
        utils::matrix(world_.get<WorldFromLocal>(part_).expect("placed").get().transform);
    EXPECT_TRUE(world_from_part.col(0).head<3>().isApprox(Eigen::Vector3d::UnitY()));
    EXPECT_TRUE(world_from_part.col(3).head<3>().isApprox(Eigen::Vector3d(1.0, 2.0, 4.0)));
    EXPECT_TRUE(transformFields(world_, part_)->rotation.isApprox(fields.rotation));

    fields.rotation = Eigen::Vector3d(30.0, -20.0, -45.0);
    fields.scale = Eigen::Vector3d::Constant(2.0);
    ASSERT_TRUE(setTransformFields(world_, part_, fields));
    EXPECT_TRUE(std::holds_alternative<Similarity>(parentFromLocal(part_)));
    const TransformFields read = transformFields(world_, part_).expect("still placed");
    EXPECT_TRUE(read.rotation.isApprox(fields.rotation, 1.0e-9));
    EXPECT_TRUE(read.scale.isApprox(fields.scale));

    fields.scale = Eigen::Vector3d(1.0, 2.0, 3.0);
    ASSERT_TRUE(setTransformFields(world_, part_, fields));
    EXPECT_TRUE(std::holds_alternative<VectorScale>(parentFromLocal(part_)));
    EXPECT_TRUE(transformFields(world_, part_)->scale.isApprox(fields.scale));
}

TEST_F(InspectorTest, AZeroScaleOrAnUnplacedEntityIsAnError) {
    TransformFields fields = transformFields(world_, part_).expect("a placed part has fields");
    fields.scale = Eigen::Vector3d(1.0, 0.0, 1.0);
    EXPECT_FALSE(setTransformFields(world_, part_, fields));
    EXPECT_TRUE(std::holds_alternative<Rigid>(parentFromLocal(part_)));

    const world::Entity unplaced = world_.create();
    EXPECT_FALSE(transformFields(world_, unplaced));
    EXPECT_FALSE(setTransformFields(world_, unplaced, {}));
}

} // namespace
} // namespace vernon

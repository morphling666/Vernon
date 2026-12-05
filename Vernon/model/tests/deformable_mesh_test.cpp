#include "model/deformable_mesh.h"

#include "render/scene/mesh_geometry.h"

#include <gtest/gtest.h>

namespace vernon {
namespace {

using Rigid = utils::RigidTransform<f64, 3>;

std::shared_ptr<const render::DeformedPose> unposed(usize particles) {
    return std::make_shared<const render::DeformedPose>(
        std::vector<Eigen::Vector3f>(particles, Eigen::Vector3f::Zero()));
}

TEST(DeformableMeshTest, PartsDeformedByAStatePoseItsParticlesInTheirOwnFrames) {
    world::World world{world::WorldOptions{1}};
    world.addDerivation<TransformHierarchy>();
    const world::Entity sheet = world.create();
    ASSERT_TRUE(world.set(sheet, ParentFromLocal{{}, Rigid::from({}, Eigen::Vector3d(1.0, 0.0, 0.0)).unwrap()}));
    const world::Entity front = world.create();
    ASSERT_TRUE(world.set(front, ParentFromLocal{sheet, Rigid::from({}, Eigen::Vector3d(0.0, 0.0, 0.5)).unwrap()}));
    const world::Entity undrawn = world.create();
    for (const world::Entity part : {front, undrawn}) {
        ASSERT_TRUE(world.set(part, DeformedBy{sheet}));
    }
    ASSERT_TRUE(world.set(front, Deformation{unposed(2)}));
    world::Schedule schedule;
    ASSERT_TRUE(schedule.add<DeformablePoses>(world));
    ASSERT_TRUE(schedule.run(Duration{0.01}));
    EXPECT_EQ(world.get<Deformation>(front)->get().pose->particles[1], Eigen::Vector3f::Zero())
        << "a part keeps its pose until its deformable has a state";

    physics::DeformableState state;
    state.positions = {{1.0, 0.0, 0.5}, {2.0, 1.0, 0.5}};
    state.velocities.assign(2, Eigen::Vector3d::Zero());
    ASSERT_TRUE(world.set(sheet, state));
    ASSERT_TRUE(schedule.run(Duration{0.01}));
    const auto first = world.get<Deformation>(front)->get().pose;
    ASSERT_EQ(first->particles.size(), 2U);
    EXPECT_TRUE(first->particles[1].isApprox(Eigen::Vector3f(1.0F, 1.0F, 0.0F))) << "particles sit in the part's frame";
    EXPECT_FALSE(world.has<Deformation>(undrawn)) << "a part that draws no deformation is given none";

    ASSERT_TRUE(schedule.run(Duration{0.01}));
    EXPECT_EQ(world.get<Deformation>(front)->get().pose, first) << "an unchanged state leaves the pose";
    world.write<physics::DeformableState>(sheet)->get().positions[1].z() = 1.0;
    ASSERT_TRUE(schedule.run(Duration{0.01}));
    const auto moved = world.get<Deformation>(front)->get().pose;
    ASSERT_NE(moved, first) << "a step replaces the pose";
    EXPECT_TRUE(moved->particles[1].isApprox(Eigen::Vector3f(1.0F, 1.0F, 0.5F)));

    const world::Entity other = world.create();
    physics::DeformableState still;
    still.positions = {{0.0, 0.0, 0.5}, {0.0, 0.0, 0.5}};
    still.velocities.assign(2, Eigen::Vector3d::Zero());
    ASSERT_TRUE(world.set(other, still));
    ASSERT_TRUE(schedule.run(Duration{0.01}));
    ASSERT_TRUE(world.set(front, DeformedBy{other}));
    ASSERT_TRUE(schedule.run(Duration{0.01}));
    EXPECT_TRUE(world.get<Deformation>(front)->get().pose->particles[1].isApprox(Eigen::Vector3f(-1.0F, 0.0F, 0.0F)))
        << "a part deformed by another state takes its pose at once";
    ASSERT_TRUE(world.destroy(other));
    EXPECT_FALSE(world.has<DeformedBy>(front)) << "destroying the deformable unlinks its parts";
}

} // namespace
} // namespace vernon

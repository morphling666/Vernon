#include "model/deformable_mesh.h"

#include "render/scene/mesh_geometry.h"
#include "scene/render_proxies.h"

#include <gtest/gtest.h>

namespace vernon {
namespace {

using Rigid = utils::RigidTransform<f64, 3>;

/// A unit square of four particles, each its own render point, ringed by its grid neighbors or itself.
std::shared_ptr<const physics::DeformableRender> square() {
    auto render = std::make_shared<physics::DeformableRender>();
    render->positions = {{0.0F, 0.0F, 0.0F}, {1.0F, 0.0F, 0.0F}, {1.0F, 1.0F, 0.0F}, {0.0F, 1.0F, 0.0F}};
    render->uvs = {{0.0F, 0.0F}, {1.0F, 0.0F}, {1.0F, 1.0F}, {0.0F, 1.0F}};
    render->triangles = {0, 1, 2, 0, 2, 3};
    geometry::MeshEmbedding &embedding = render->embedding;
    embedding.particles = 4;
    for (i32 point = 0; point < 4; ++point) {
        embedding.corners.emplace_back(point, point, point, point);
        embedding.weights.emplace_back(1.0F, 0.0F, 0.0F, 0.0F);
        embedding.offsets.emplace_back(Eigen::Vector3f::Zero());
        embedding.axes.emplace_back(Eigen::Vector3f::Zero());
    }
    embedding.rings = {{1, 3, 0, 0}, {1, 2, 0, 1}, {2, 2, 3, 1}, {2, 3, 3, 0}};
    return render;
}

TEST(DeformableMeshTest, AStateDrawsItsRestMeshAndPosesItInItsEntitysFrame) {
    world::World world{world::WorldOptions{1}};
    world.addDerivation<TransformHierarchy>();
    world.addDerivation<RenderProxies>();
    const world::Entity sheet = world.create();
    ASSERT_TRUE(world.set(sheet, ParentFromLocal{{}, Rigid::from({}, Eigen::Vector3d(1.0, 0.0, 0.0)).unwrap()}));
    physics::DeformableState state;
    state.positions = {{1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {2.0, 1.0, 0.0}, {1.0, 1.0, 0.0}};
    state.velocities.assign(4, Eigen::Vector3d::Zero());
    state.render = square();
    ASSERT_TRUE(world.set(sheet, state));
    world::Schedule schedule;
    ASSERT_TRUE(schedule.add<DeformablePoses>(world));
    ASSERT_TRUE(schedule.run(Duration{0.01}));
    EXPECT_FALSE(drawDeformable(world, world.create())) << "an entity without a state has nothing to draw";

    auto drawn = drawDeformable(world, sheet);
    ASSERT_TRUE(drawn) << drawn.unwrap_err();
    const render::Geometry geometry = drawn.unwrap().geometry();
    EXPECT_EQ(world.get<MeshRenderer>(sheet)->get().mesh, drawn.unwrap().entity());
    EXPECT_EQ(geometry.kind, render::deformedMeshKind());
    EXPECT_EQ(geometry.usage, render::GeometryUsage::Static) << "a step changes the pose, never the record";
    const auto rest = render::geometryMesh(geometry);
    ASSERT_NE(rest, nullptr);
    EXPECT_TRUE(rest->positions()[2].isApprox(Eigen::Vector3f(1.0F, 1.0F, 0.0F)));
    const auto first = world.get<Deformation>(sheet)->get().pose;
    ASSERT_NE(first, nullptr);
    EXPECT_TRUE(first->particles[1].isApprox(Eigen::Vector3f(1.0F, 0.0F, 0.0F))) << "particles sit in the frame";
    ASSERT_TRUE(world.has<DrawnProxy>(sheet)) << world.get<UndrawnProxy>(sheet)->get().reason;
    EXPECT_EQ(world.get<DrawnProxy>(sheet)->get().kind_data, first);

    world.write<physics::DeformableState>(sheet)->get().positions[2].z() = 0.5;
    ASSERT_TRUE(schedule.run(Duration{0.01}));
    const auto moved = world.get<Deformation>(sheet)->get().pose;
    ASSERT_NE(moved, first) << "a step replaces the pose";
    EXPECT_TRUE(moved->particles[2].isApprox(Eigen::Vector3f(1.0F, 1.0F, 0.5F)));
    EXPECT_EQ(Mesh::cast(world, drawn.unwrap().entity()).unwrap().geometry().input, geometry.input);
    const DrawnProxy &proxy = world.get<DrawnProxy>(sheet)->get();
    EXPECT_EQ(proxy.kind_data, moved);
    EXPECT_GE(proxy.local_bounds.maxVertex().z(), 0.5F) << "the bounds follow the raised particle";
}

TEST(DeformableMeshTest, ADeformedMeshRefusesAnEmbeddingThatDoesNotFitItsMesh) {
    auto render = std::make_shared<physics::DeformableRender>(*square());
    render->embedding.rings[0] = {4, 0, 0, 0};
    world::World world{world::WorldOptions{1}};
    const world::Entity sheet = world.create();
    physics::DeformableState state;
    state.positions.assign(4, Eigen::Vector3d::Zero());
    state.render = render;
    ASSERT_TRUE(world.set(sheet, state));
    auto drawn = drawDeformable(world, sheet);
    ASSERT_FALSE(drawn);
    EXPECT_NE(drawn.unwrap_err().find("rings a point"), std::string::npos) << drawn.unwrap_err();
}

} // namespace
} // namespace vernon

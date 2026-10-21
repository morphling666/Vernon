#include "geometry/surface_mesh/shapes.h"
#include "scene/component/mesh_component.h"

#include <gtest/gtest.h>

namespace vernon {
namespace {

TEST(MeshComponentTest, MaterialsAreAssignedToNamedSlots) {
    geometry::SurfaceMesh plane = geometry::planeMesh();
    geometry::setMaterialSlotNames(plane.attributes(), {"floor"}).expect("the mesh domain holds names");
    MeshComponent component;
    auto built = component.build(std::move(plane));
    ASSERT_TRUE(built) << built.unwrap_err();

    EXPECT_TRUE(component.setMaterial(nullptr, "floor"));
    EXPECT_EQ(component.materials().count(0), 1U);
    EXPECT_FALSE(component.setMaterial(nullptr, "wall"));
    EXPECT_FALSE(component.setMaterial(nullptr, ""));
    EXPECT_EQ(component.materials().size(), 1U);
}

TEST(MeshComponentTest, TransformsMoveTheBoundsButNotTheVertices) {
    MeshComponent component;
    auto built = component.build(geometry::boxMesh(Eigen::Vector3f::Constant(2.0F)));
    ASSERT_TRUE(built) << built.unwrap_err();
    const MeshRow &row = component.mesh().row().unwrap().get();
    const u64 revision = row.revision;

    component.translate({5.0F, 0.0F, 0.0F});
    const geometry::AxisAlignedBound3f bounds = component.getAxisAlignedBound();
    EXPECT_TRUE(bounds.minVertex().isApprox(Eigen::Vector3f(4.0F, -1.0F, -1.0F))) << bounds.minVertex().transpose();
    EXPECT_TRUE(bounds.maxVertex().isApprox(Eigen::Vector3f(6.0F, 1.0F, 1.0F))) << bounds.maxVertex().transpose();
    EXPECT_TRUE(component.center().isApprox(Eigen::Vector3f(5.0F, 0.0F, 0.0F)));
    const MeshRow &moved = component.mesh().row().unwrap().get();
    EXPECT_EQ(moved.revision, revision);
    EXPECT_TRUE(moved.value.bounds.center().isZero());
}

TEST(MeshComponentTest, FailedEditsLeaveTheDocumentAndTheMesh) {
    MeshComponent dropped;
    ASSERT_TRUE(dropped.build(geometry::boxMesh()));
    EXPECT_FALSE(dropped.edit([](geometry::SurfaceMesh &) -> Result<Unit, std::string> { return Ok(unit); }));

    MeshComponent kept;
    ASSERT_TRUE(kept.build(geometry::boxMesh(), MeshDocument::Keep));
    const u64 revision = kept.mesh().row().unwrap().get().revision;
    auto edited = kept.edit([](geometry::SurfaceMesh &mesh) -> Result<Unit, std::string> {
        const Eigen::Vector3f moved = mesh.positions().front() + Eigen::Vector3f::Constant(10.0F);
        mesh.attributes().set(geometry::attributes::position, 0, moved).expect("an existing point");
        return Err(std::string("refused"));
    });
    ASSERT_FALSE(edited);
    EXPECT_EQ(edited.unwrap_err(), "refused");
    EXPECT_EQ(kept.mesh().row().unwrap().get().revision, revision);
    EXPECT_TRUE(kept.document().unwrap().get().positions().front().isApprox(Eigen::Vector3f::Constant(-0.5F)));
}

} // namespace
} // namespace vernon

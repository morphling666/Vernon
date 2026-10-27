#ifndef VERNON_RENDER_MESH_GEOMETRY_H
#define VERNON_RENDER_MESH_GEOMETRY_H

#include "geometry/surface_mesh/surface_mesh.h"
#include "render/scene/geometry_kind.h"

#include <memory>
#include <vector>

namespace vernon::render {

/// The input of the mesh kinds. They read the mesh's position, normal, tangent and uv0 (tangent w +1 or -1), and
/// color0 when it has one; a SkinnedMesh also reads its joint indices and weights, whose weights must be non-negative
/// and sum to one per point.
/// Faces are drawn as `SurfaceMesh::faceTriangles`, one section per `material_slot`.
struct MeshInput : GeometryInput {
    explicit MeshInput(std::shared_ptr<const geometry::SurfaceMesh> mesh) : mesh(std::move(mesh)) {}

    std::shared_ptr<const geometry::SurfaceMesh> mesh;
};

struct MeshPayload : GeometryPayload {
    /// The triangles of every section in section order, as representative corners: corners at one point with equal
    /// normal, uv0, tangent and color0 share one of them, so they share one vertex-shader invocation as a welded
    /// vertex would.
    std::vector<u32> indices;
    /// Per joint up to the highest one a face's points weight, the bind-pose bounds of the points it weights; empty
    /// for joints that weight none. Empty for a StaticMesh.
    std::vector<geometry::AxisAlignedBound3f> joint_bounds;

    /// The joints a pose must provide.
    u32 jointCount() const { return static_cast<u32>(joint_bounds.size()); }
};

/// The kind data of a SkinnedMesh: joint matrices, row-major 4x4 per joint, each taking a bind-pose vertex to the
/// proxy's local space.
struct SkinPose : GeometryKindData {
    explicit SkinPose(std::vector<f32> bones) : bones(std::move(bones)) {}

    std::vector<f32> bones;

    u32 jointCount() const { return static_cast<u32>(bones.size() / 16); }
    Result<Unit, std::string> validate() const override;
};

/// The only mesh kind that may be Dynamic: a skinned mesh deforms by its pose instead.
GeometryKindId staticMeshKind();
/// Draws each proxy under its `SkinPose`, whose bounds are the union of each joint's bind-pose box under its matrix,
/// which contains every posed vertex because the weights are convex.
GeometryKindId skinnedMeshKind();

std::shared_ptr<const MeshInput> meshInput(std::shared_ptr<const geometry::SurfaceMesh> mesh);
GeometryDesc meshGeometry(std::shared_ptr<const geometry::SurfaceMesh> mesh,
                          GeometryUsage usage = GeometryUsage::Static);
GeometryDesc skinnedMeshGeometry(std::shared_ptr<const geometry::SurfaceMesh> mesh);

/// The mesh `geometry` was made of; null for a kind not made of a `MeshInput`.
std::shared_ptr<const geometry::SurfaceMesh> geometryMesh(const Geometry &geometry);

} // namespace vernon::render

#endif

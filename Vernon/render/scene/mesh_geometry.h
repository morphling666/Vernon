#ifndef VERNON_RENDER_MESH_GEOMETRY_H
#define VERNON_RENDER_MESH_GEOMETRY_H

#include "geometry/common/mesh_embedding.hpp"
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

/// The input of a DeformedMesh: its mesh, read as a StaticMesh's in its rest pose, and how particles carry the mesh's
/// points, one embedded point per mesh point.
struct DeformedMeshInput : MeshInput {
    DeformedMeshInput(std::shared_ptr<const geometry::SurfaceMesh> mesh, geometry::MeshEmbedding embedding)
        : MeshInput(std::move(mesh)), embedding(std::move(embedding)) {}

    geometry::MeshEmbedding embedding;
};

struct DeformedMeshPayload : MeshPayload {
    /// The longest offset, and the most an embedded point's weights fall below zero in sum.
    f32 offset_reach{};
    f32 extrapolation{};
};

/// The input of a ParticleMesh: its mesh, of a small shape per particle whose points' positions are their offsets from
/// the particle, and per mesh point its particle among `particles`.
struct ParticleMeshInput : MeshInput {
    ParticleMeshInput(std::shared_ptr<const geometry::SurfaceMesh> mesh, std::vector<u32> owners, u32 particles)
        : MeshInput(std::move(mesh)), owners(std::move(owners)), particles(particles) {}

    std::vector<u32> owners;
    u32 particles{};
};

struct ParticleMeshPayload : MeshPayload {
    /// The longest offset.
    f32 offset_reach{};
};

/// The kind data of a DeformedMesh or a ParticleMesh: its particles' positions in the proxy's local space.
struct DeformedPose : GeometryKindData {
    explicit DeformedPose(std::vector<Eigen::Vector3f> particles) : particles(std::move(particles)) {}

    std::vector<Eigen::Vector3f> particles;

    Result<Unit, std::string> validate() const override;
};

/// The only mesh kind that may be Dynamic: a skinned mesh deforms by its pose instead.
GeometryKindId staticMeshKind();
/// Draws each proxy under its `SkinPose`, whose bounds are the union of each joint's bind-pose box under its matrix,
/// which contains every posed vertex because the weights are convex.
GeometryKindId skinnedMeshKind();
/// Draws each proxy where its `DeformedPose` carries the mesh's points, with the normals and tangents the points'
/// rings give. Its bounds are the particles' box grown by the longest offset and by how far negative weights
/// extrapolate past the particles.
GeometryKindId deformedMeshKind();
/// Draws each proxy with every point offset from where its `DeformedPose` puts the point's particle. Its bounds are
/// the particles' box grown by the longest offset.
GeometryKindId particleMeshKind();

std::shared_ptr<const MeshInput> meshInput(std::shared_ptr<const geometry::SurfaceMesh> mesh);
GeometryDesc meshGeometry(std::shared_ptr<const geometry::SurfaceMesh> mesh,
                          GeometryUsage usage = GeometryUsage::Static);
GeometryDesc skinnedMeshGeometry(std::shared_ptr<const geometry::SurfaceMesh> mesh);
GeometryDesc deformedMeshGeometry(std::shared_ptr<const geometry::SurfaceMesh> mesh, geometry::MeshEmbedding embedding);
GeometryDesc particleMeshGeometry(std::shared_ptr<const geometry::SurfaceMesh> mesh, std::vector<u32> owners,
                                  u32 particles);

/// The mesh `geometry` was made of; null for a kind not made of a `MeshInput`.
std::shared_ptr<const geometry::SurfaceMesh> geometryMesh(const Geometry &geometry);

} // namespace vernon::render

#endif

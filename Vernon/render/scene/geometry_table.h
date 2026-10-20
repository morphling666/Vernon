#ifndef VERNON_RENDER_GEOMETRY_TABLE_H
#define VERNON_RENDER_GEOMETRY_TABLE_H

#include "render/scene/generational_table.h"
#include "render/scene/render_scene.h"

#include <Eigen/Geometry>

#include <memory>
#include <string>
#include <vector>

namespace vernon::render {

/// The geometry binding group a row's fetch function reads; one Program variant axis of every raster context.
enum class GeometryKind : u8 { StaticMesh, SkinnedMesh };

/// Vertex streams of a static mesh as flat f32 rows (positions and normals xyz, tangents xyzw, uvs uv). Immutable
/// once shared, so GPU mirrors upload it without copying.
struct StaticMeshData {
    std::vector<f32> positions;
    std::vector<f32> normals;
    // xyz: unit direction of increasing u, orthogonal to the normal. w: +1 or -1, so cross(normal, xyz) * w points
    // toward increasing v. `generateTangents` fills them.
    std::vector<f32> tangents;
    std::vector<f32> uvs;
    std::vector<u32> indices;

    u32 vertexCount() const { return static_cast<u32>(positions.size() / 3); }
};

/// A range of the index buffer drawn with one material. Indices are relative to `base_vertex`.
struct GeometrySection {
    u32 first_index{};
    u32 index_count{};
    u32 base_vertex{};
};

/// Fills `mesh.tangents` from the triangles of `sections`. Vertices no triangle maps to a uv area keep a tangent
/// perpendicular to their normal, so every row is a valid frame.
Result<Unit, std::string> generateTangents(StaticMeshData &mesh, const std::vector<GeometrySection> &sections);

/// Four joint influences per vertex of a skinned mesh, rows parallel to its `StaticMeshData` streams. Each row's
/// weights are non-negative and sum to one, so a posed vertex is a convex combination of its joints' transforms of it.
struct SkinStreams {
    std::vector<u32> joints;
    std::vector<f32> weights;
};

struct GeometryDesc {
    GeometryKind kind{GeometryKind::StaticMesh};
    std::shared_ptr<const StaticMeshData> mesh;
    std::vector<GeometrySection> sections;
    /// Present exactly for `SkinnedMesh`.
    std::shared_ptr<const SkinStreams> skin;
};

struct Geometry {
    GeometryKind kind{GeometryKind::StaticMesh};
    std::shared_ptr<const StaticMeshData> mesh;
    std::vector<GeometrySection> sections;
    std::shared_ptr<const SkinStreams> skin;
    /// Bind-pose bounds.
    Eigen::AlignedBox3f bounds;
    /// Per joint up to the highest one a section's vertex weights, the bind-pose bounds of the vertices it weights;
    /// empty for joints that weight none. Empty for static meshes.
    std::vector<Eigen::AlignedBox3f> joint_bounds;

    /// The joints a pose must provide.
    u32 jointCount() const { return static_cast<u32>(joint_bounds.size()); }
};

/// CPU table of drawable geometry behind `GeometryHandle`. Device buffers and binding sets are GPU mirrors keyed by
/// slot and row revision, owned by the frame that draws them.
class GeometryTable {
public:
    using Row = GenerationalTable<GeometryTag, Geometry>::Row;

    Result<GeometryHandle, std::string> add(const GeometryDesc &desc);
    Result<Unit, std::string> set(GeometryHandle handle, const GeometryDesc &desc);
    Result<Unit, std::string> remove(GeometryHandle handle) { return rows_.remove(handle); }

    bool contains(GeometryHandle handle) const { return rows_.contains(handle); }
    ConstOptionRef<Row> find(GeometryHandle handle) const { return rows_.find(handle); }
    const std::vector<Row> &rows() const { return rows_.rows(); }
    usize size() const { return rows_.size(); }
    usize slotCapacity() const { return rows_.slotCapacity(); }

    Result<Unit, std::string> validate() const;

private:
    GenerationalTable<GeometryTag, Geometry> rows_;
};

/// Checks a description and computes the bounds of the vertices its sections reference.
Result<Geometry, std::string> makeGeometry(const GeometryDesc &desc);

/// Local bounds of skinned `geometry` under `pose`: the union of each joint's bind-pose box under its matrix, which
/// contains every posed vertex because the weights are convex.
Result<Eigen::AlignedBox3f, std::string> posedBounds(const Geometry &geometry, const SkinPose &pose);

} // namespace vernon::render

#endif

#ifndef VERNON_RENDER_GEOMETRY_TABLE_H
#define VERNON_RENDER_GEOMETRY_TABLE_H

#include "geometry/surface_mesh/surface_mesh.h"
#include "render/scene/generational_table.h"
#include "render/scene/render_scene.h"
#include "render/scene/terrain_patch.h"

#include <Eigen/Geometry>

#include <memory>
#include <string>
#include <vector>

namespace vernon::render {

/// The geometry binding group a row's fetch function reads; one Program variant axis of every raster context.
enum class GeometryKind : u8 { StaticMesh, SkinnedMesh, Terrain };

/// The faces of one material slot: a range of the row's triangle indices.
struct GeometrySection {
    u32 first_index{};
    u32 index_count{};
    /// The `material_slot` of the faces; sections ascend by slot, and a slot without faces has none.
    u32 slot{};

    friend bool operator==(const GeometrySection &left, const GeometrySection &right) {
        return left.first_index == right.first_index && left.index_count == right.index_count &&
               left.slot == right.slot;
    }
};

/// How a geometry's content changes. A Static row changes only through `GeometryTable::set`, a new revision drawn from
/// new device buffers. A Dynamic row also takes `GeometryTable::write`, which keeps its revision and buffer sizes and
/// is uploaded into the row's device buffers in place, only the columns that changed.
enum class GeometryUsage : u8 { Static, Dynamic };

/// A mesh or a terrain patch drawn as one geometry kind. The mesh kinds read the mesh's position, normal, tangent and
/// uv0 (tangent w +1 or -1); a SkinnedMesh also reads its joint indices and weights, whose weights must be non-negative
/// and sum to one per point. Faces are drawn as `SurfaceMesh::faceTriangles`. A Terrain has a patch and no mesh, and
/// one section of slot 0 drawing its grid and skirt.
struct GeometryDesc {
    GeometryKind kind{GeometryKind::StaticMesh};
    std::shared_ptr<const geometry::SurfaceMesh> mesh;
    /// Dynamic only for `StaticMesh`: a skinned mesh deforms by its pose.
    GeometryUsage usage{GeometryUsage::Static};
    std::shared_ptr<const TerrainPatch> terrain;
};

struct Geometry {
    GeometryKind kind{GeometryKind::StaticMesh};
    std::shared_ptr<const geometry::SurfaceMesh> mesh;
    /// The triangles of every section in section order, as representative corners: corners at one point with equal
    /// normal, uv0 and tangent share one of them, so they share one vertex-shader invocation as a welded vertex would.
    /// Empty for a terrain, whose section draws the shared grid of its resolution.
    std::vector<u32> indices;
    std::vector<GeometrySection> sections;
    /// Bind-pose bounds of the points the faces reference; a terrain's are relative to `terrainPatchOrigin`.
    Eigen::AlignedBox3f bounds;
    /// Per joint up to the highest one a face's points weight, the bind-pose bounds of the points it weights; empty
    /// for joints that weight none. Empty for static meshes.
    std::vector<Eigen::AlignedBox3f> joint_bounds;
    GeometryUsage usage{GeometryUsage::Static};
    /// The `GeometryTable::write`s since the row's revision; always 0 for a Static row.
    u64 writes{};
    std::shared_ptr<const TerrainPatch> terrain;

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
    /// Replaces the mesh of a Dynamic row with one of the same topology and sections, typically an edited copy of the
    /// current one, so that mirrors upload only the columns written since. A producer whose topology changes makes a
    /// new revision with `set` instead. Proxies of the row keep the local bounds they were given, so a write that moves
    /// the bounds must be followed by `RenderScene::setGeometry`.
    Result<Unit, std::string> write(GeometryHandle handle, std::shared_ptr<const geometry::SurfaceMesh> mesh);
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

/// Checks a description and derives its triangle indices, sections and bounds.
Result<Geometry, std::string> makeGeometry(const GeometryDesc &desc);
/// What a Dynamic `current` becomes when `mesh` replaces its mesh in place.
Result<Geometry, std::string> writeGeometry(const Geometry &current, std::shared_ptr<const geometry::SurfaceMesh> mesh);
/// Checks that `geometry` is what `makeGeometry` makes of its description and was written in place only if Dynamic.
Result<Unit, std::string> validateGeometry(const Geometry &geometry);

/// Local bounds of skinned `geometry` under `pose`: the union of each joint's bind-pose box under its matrix, which
/// contains every posed vertex because the weights are convex.
Result<Eigen::AlignedBox3f, std::string> posedBounds(const Geometry &geometry, const SkinPose &pose);

} // namespace vernon::render

#endif

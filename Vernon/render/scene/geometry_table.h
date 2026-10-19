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
enum class GeometryKind : u8 { StaticMesh };

/// Vertex streams of a static mesh as flat f32 rows (positions and normals xyz, uvs uv). Immutable once shared, so
/// GPU mirrors upload it without copying.
struct StaticMeshData {
    std::vector<f32> positions;
    std::vector<f32> normals;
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

struct GeometryDesc {
    GeometryKind kind{GeometryKind::StaticMesh};
    std::shared_ptr<const StaticMeshData> mesh;
    std::vector<GeometrySection> sections;
};

struct Geometry {
    GeometryKind kind{GeometryKind::StaticMesh};
    std::shared_ptr<const StaticMeshData> mesh;
    std::vector<GeometrySection> sections;
    Eigen::AlignedBox3f bounds;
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

} // namespace vernon::render

#endif

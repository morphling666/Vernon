#include "render/scene/geometry_table.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace vernon::render {
namespace {

bool finite(const std::vector<f32> &values) {
    return std::all_of(values.begin(), values.end(), [](f32 value) { return std::isfinite(value); });
}

Result<Unit, std::string> validateMesh(const StaticMeshData &mesh) {
    if (mesh.positions.empty() || mesh.positions.size() % 3 != 0) {
        return Err("Static mesh positions must be non-empty xyz rows");
    }
    const usize vertices = mesh.positions.size() / 3;
    if (mesh.normals.size() != vertices * 3 || mesh.uvs.size() != vertices * 2) {
        return Err("Static mesh normals and uvs must have one row per position");
    }
    if (vertices > std::numeric_limits<u32>::max()) {
        return Err("Static mesh has more vertices than a u32 index addresses");
    }
    if (mesh.indices.empty()) {
        return Err("Static mesh indices must be non-empty");
    }
    if (!finite(mesh.positions) || !finite(mesh.normals) || !finite(mesh.uvs)) {
        return Err("Static mesh vertex streams must be finite");
    }
    return Ok(unit);
}

} // namespace

Result<Geometry, std::string> makeGeometry(const GeometryDesc &desc) {
    if (desc.kind != GeometryKind::StaticMesh) {
        return Err("Unknown geometry kind");
    }
    if (desc.mesh == nullptr) {
        return Err("Geometry requires a mesh");
    }
    auto mesh = validateMesh(*desc.mesh);
    if (!mesh) {
        return Err(std::move(mesh).unwrap_err());
    }
    if (desc.sections.empty()) {
        return Err("Geometry requires at least one section");
    }
    const StaticMeshData &data = *desc.mesh;
    const u64 vertices = data.vertexCount();
    Eigen::AlignedBox3f bounds;
    for (const GeometrySection &section : desc.sections) {
        if (section.index_count == 0 || section.index_count % 3 != 0) {
            return Err("Geometry section must draw whole triangles");
        }
        if (section.first_index > data.indices.size() ||
            section.index_count > data.indices.size() - section.first_index) {
            return Err("Geometry section lies outside the index buffer");
        }
        for (u32 corner = 0; corner < section.index_count; ++corner) {
            const u64 vertex = static_cast<u64>(data.indices[section.first_index + corner]) + section.base_vertex;
            if (vertex >= vertices) {
                return Err("Geometry section references a vertex past the vertex streams");
            }
            bounds.extend(Eigen::Vector3f(data.positions[vertex * 3], data.positions[(vertex * 3) + 1],
                                          data.positions[(vertex * 3) + 2]));
        }
    }
    return Ok(Geometry{desc.kind, desc.mesh, desc.sections, bounds});
}

Result<GeometryHandle, std::string> GeometryTable::add(const GeometryDesc &desc) {
    auto geometry = makeGeometry(desc);
    if (!geometry) {
        return Err(std::move(geometry).unwrap_err());
    }
    return rows_.add(std::move(geometry).unwrap());
}

Result<Unit, std::string> GeometryTable::set(GeometryHandle handle, const GeometryDesc &desc) {
    if (!rows_.contains(handle)) {
        return Err("Table handle is stale or invalid");
    }
    auto geometry = makeGeometry(desc);
    if (!geometry) {
        return Err(std::move(geometry).unwrap_err());
    }
    return rows_.replace(handle, std::move(geometry).unwrap());
}

Result<Unit, std::string> GeometryTable::validate() const {
    auto table = rows_.validate();
    if (!table) {
        return table;
    }
    for (const Row &row : rows_.rows()) {
        auto rebuilt = makeGeometry({row.value.kind, row.value.mesh, row.value.sections});
        if (!rebuilt) {
            return Err("Geometry row is invalid: " + rebuilt.unwrap_err());
        }
        const Eigen::AlignedBox3f &bounds = rebuilt.unwrap().bounds;
        if (bounds.min() != row.value.bounds.min() || bounds.max() != row.value.bounds.max()) {
            return Err("Geometry row bounds are stale");
        }
    }
    return Ok(unit);
}

} // namespace vernon::render

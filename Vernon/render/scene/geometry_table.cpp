#include "render/scene/geometry_table.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace vernon::render {
namespace {

// The rounding of dividing four weights by their sum; producers renormalize quantized rows (glTF stores 8 or 16 bits).
constexpr f32 skin_weight_tolerance = 1.0e-5F;

bool finite(const std::vector<f32> &values) {
    return std::all_of(values.begin(), values.end(), [](f32 value) { return std::isfinite(value); });
}

Eigen::Vector3f row3(const std::vector<f32> &stream, u64 vertex) {
    return {stream[vertex * 3], stream[(vertex * 3) + 1], stream[(vertex * 3) + 2]};
}

Eigen::Vector2f row2(const std::vector<f32> &stream, u64 vertex) {
    return {stream[vertex * 2], stream[(vertex * 2) + 1]};
}

/// Every stream but the tangents, which are derived from the others.
Result<Unit, std::string> validateSourceStreams(const StaticMeshData &mesh) {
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

Result<Unit, std::string> validateMesh(const StaticMeshData &mesh) {
    auto sources = validateSourceStreams(mesh);
    if (!sources) {
        return sources;
    }
    if (mesh.tangents.size() != static_cast<usize>(mesh.vertexCount()) * 4 || !finite(mesh.tangents)) {
        return Err("Static mesh tangents must be finite xyzw rows, one per position");
    }
    for (usize sign = 3; sign < mesh.tangents.size(); sign += 4) {
        if (std::abs(mesh.tangents[sign]) != 1.0F) {
            return Err("Static mesh tangent w must be +1 or -1");
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> validateSkin(const SkinStreams &skin, u64 vertices) {
    if (skin.joints.size() != vertices * 4 || skin.weights.size() != vertices * 4) {
        return Err("Skin streams must have four joints and weights per vertex");
    }
    for (u64 vertex = 0; vertex < vertices; ++vertex) {
        f32 sum = 0.0F;
        for (u64 influence = vertex * 4; influence < (vertex * 4) + 4; ++influence) {
            const f32 weight = skin.weights[influence];
            if (!std::isfinite(weight) || weight < 0.0F) {
                return Err("Skin weights must be finite and non-negative");
            }
            sum += weight;
        }
        if (std::abs(sum - 1.0F) > skin_weight_tolerance) {
            return Err("Skin weights of vertex " + std::to_string(vertex) + " sum to " + std::to_string(sum) +
                       ", not one");
        }
    }
    return Ok(unit);
}

/// Calls `visit(corner, vertex)` for every corner of `section` after checking that it lies inside the streams.
template <typename Visit>
Result<Unit, std::string> visitSection(const StaticMeshData &mesh, const GeometrySection &section, Visit &&visit) {
    if (section.index_count == 0 || section.index_count % 3 != 0) {
        return Err("Geometry section must draw whole triangles");
    }
    if (section.first_index > mesh.indices.size() || section.index_count > mesh.indices.size() - section.first_index) {
        return Err("Geometry section lies outside the index buffer");
    }
    const u64 vertices = mesh.vertexCount();
    for (u32 corner = 0; corner < section.index_count; ++corner) {
        const u64 vertex = static_cast<u64>(mesh.indices[section.first_index + corner]) + section.base_vertex;
        if (vertex >= vertices) {
            return Err("Geometry section references a vertex past the vertex streams");
        }
        visit(corner, vertex);
    }
    return Ok(unit);
}

} // namespace

Result<Unit, std::string> generateTangents(StaticMeshData &mesh, const std::vector<GeometrySection> &sections) {
    auto sources = validateSourceStreams(mesh);
    if (!sources) {
        return sources;
    }
    const u64 vertices = mesh.vertexCount();
    // Per vertex, the sums of the position derivatives along u and v of the triangles around it (Lengyel 2001).
    std::vector<Eigen::Vector3f> along_u(vertices, Eigen::Vector3f::Zero());
    std::vector<Eigen::Vector3f> along_v(vertices, Eigen::Vector3f::Zero());
    std::array<u64, 3> triangle{};
    for (const GeometrySection &section : sections) {
        auto visited = visitSection(mesh, section, [&](u32 corner, u64 vertex) {
            triangle[corner % 3] = vertex;
            if (corner % 3 != 2) {
                return;
            }
            const Eigen::Vector3f origin = row3(mesh.positions, triangle[0]);
            const Eigen::Vector3f edge1 = row3(mesh.positions, triangle[1]) - origin;
            const Eigen::Vector3f edge2 = row3(mesh.positions, triangle[2]) - origin;
            const Eigen::Vector2f uv_origin = row2(mesh.uvs, triangle[0]);
            const Eigen::Vector2f uv1 = row2(mesh.uvs, triangle[1]) - uv_origin;
            const Eigen::Vector2f uv2 = row2(mesh.uvs, triangle[2]) - uv_origin;
            const f32 determinant = (uv1.x() * uv2.y()) - (uv2.x() * uv1.y());
            if (determinant == 0.0F) {
                return;
            }
            const Eigen::Vector3f du = ((edge1 * uv2.y()) - (edge2 * uv1.y())) / determinant;
            const Eigen::Vector3f dv = ((edge2 * uv1.x()) - (edge1 * uv2.x())) / determinant;
            if (!du.allFinite() || !dv.allFinite()) {
                return;
            }
            for (const u64 index : triangle) {
                along_u[index] += du;
                along_v[index] += dv;
            }
        });
        if (!visited) {
            return visited;
        }
    }
    mesh.tangents.resize(vertices * 4);
    for (u64 vertex = 0; vertex < vertices; ++vertex) {
        const Eigen::Vector3f normal_row = row3(mesh.normals, vertex);
        const Eigen::Vector3f normal =
            normal_row.squaredNorm() > 0.0F ? normal_row.normalized() : Eigen::Vector3f::UnitZ();
        Eigen::Vector3f tangent = along_u[vertex] - (normal * normal.dot(along_u[vertex]));
        tangent =
            tangent.squaredNorm() > std::numeric_limits<f32>::min() ? tangent.normalized() : normal.unitOrthogonal();
        const f32 sign = normal.cross(tangent).dot(along_v[vertex]) < 0.0F ? -1.0F : 1.0F;
        std::copy_n(tangent.data(), 3, mesh.tangents.begin() + static_cast<std::ptrdiff_t>(vertex * 4));
        mesh.tangents[(vertex * 4) + 3] = sign;
    }
    return Ok(unit);
}

Result<Geometry, std::string> makeGeometry(const GeometryDesc &desc) {
    if (desc.kind != GeometryKind::StaticMesh && desc.kind != GeometryKind::SkinnedMesh) {
        return Err("Unknown geometry kind");
    }
    if (desc.mesh == nullptr) {
        return Err("Geometry requires a mesh");
    }
    auto mesh = validateMesh(*desc.mesh);
    if (!mesh) {
        return Err(std::move(mesh).unwrap_err());
    }
    if ((desc.kind == GeometryKind::SkinnedMesh) != (desc.skin != nullptr)) {
        return Err("Geometry has skin streams exactly when it is a skinned mesh");
    }
    if (desc.skin != nullptr) {
        auto skin = validateSkin(*desc.skin, desc.mesh->vertexCount());
        if (!skin) {
            return Err(std::move(skin).unwrap_err());
        }
    }
    if (desc.sections.empty()) {
        return Err("Geometry requires at least one section");
    }
    const StaticMeshData &data = *desc.mesh;
    Geometry geometry{desc.kind, desc.mesh, desc.sections, desc.skin, {}, {}};
    for (const GeometrySection &section : desc.sections) {
        auto visited = visitSection(data, section, [&](u32, u64 vertex) {
            const Eigen::Vector3f position = row3(data.positions, vertex);
            geometry.bounds.extend(position);
            if (desc.skin == nullptr) {
                return;
            }
            for (u64 influence = vertex * 4; influence < (vertex * 4) + 4; ++influence) {
                if (desc.skin->weights[influence] == 0.0F) {
                    continue;
                }
                const u32 joint = desc.skin->joints[influence];
                if (joint >= geometry.joint_bounds.size()) {
                    geometry.joint_bounds.resize(joint + 1);
                }
                geometry.joint_bounds[joint].extend(position);
            }
        });
        if (!visited) {
            return Err(std::move(visited).unwrap_err());
        }
    }
    return Ok(std::move(geometry));
}

Result<Eigen::AlignedBox3f, std::string> posedBounds(const Geometry &geometry, const SkinPose &pose) {
    if (geometry.kind != GeometryKind::SkinnedMesh) {
        return Err("Only skinned geometry has posed bounds");
    }
    if (pose.jointCount() < geometry.jointCount()) {
        return Err("Pose has " + std::to_string(pose.jointCount()) + " joints but the geometry weights " +
                   std::to_string(geometry.jointCount()));
    }
    Eigen::AlignedBox3f bounds;
    for (u32 joint = 0; joint < geometry.jointCount(); ++joint) {
        const Eigen::AlignedBox3f &box = geometry.joint_bounds[joint];
        if (box.isEmpty()) {
            continue;
        }
        const Eigen::Map<const Eigen::Matrix<f32, 4, 4, Eigen::RowMajor>> bone(pose.bones.data() + (joint * 16));
        // Corners of an affine image of a box bound it exactly, so the eight transformed corners suffice.
        for (u32 corner = 0; corner < 8; ++corner) {
            const Eigen::Vector3f point = box.corner(static_cast<Eigen::AlignedBox3f::CornerType>(corner));
            bounds.extend((bone.topLeftCorner<3, 3>() * point) + bone.topRightCorner<3, 1>());
        }
    }
    return Ok(bounds);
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
        auto rebuilt = makeGeometry({row.value.kind, row.value.mesh, row.value.sections, row.value.skin});
        if (!rebuilt) {
            return Err("Geometry row is invalid: " + rebuilt.unwrap_err());
        }
        const auto same = [](const Eigen::AlignedBox3f &left, const Eigen::AlignedBox3f &right) {
            return left.isEmpty() == right.isEmpty() &&
                   (left.isEmpty() || (left.min() == right.min() && left.max() == right.max()));
        };
        const std::vector<Eigen::AlignedBox3f> &joints = rebuilt.unwrap().joint_bounds;
        if (!same(rebuilt.unwrap().bounds, row.value.bounds) || joints.size() != row.value.joint_bounds.size() ||
            !std::equal(joints.begin(), joints.end(), row.value.joint_bounds.begin(), same)) {
            return Err("Geometry row bounds are stale");
        }
    }
    return Ok(unit);
}

} // namespace vernon::render

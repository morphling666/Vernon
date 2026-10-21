#include "render/scene/geometry_table.h"

#include "utils/common.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <unordered_map>

namespace vernon::render {
namespace {

namespace attributes = geometry::attributes;
using geometry::CornerIndex;
using geometry::FaceIndex;
using geometry::SurfaceMesh;

// The rounding of dividing four weights by their sum; producers renormalize quantized rows (glTF stores 8 or 16 bits).
constexpr f32 skin_weight_tolerance = 1.0e-5F;

template <typename T>
Result<std::reference_wrapper<const std::vector<T>>, std::string> column(const SurfaceMesh &mesh,
                                                                         const geometry::Attribute<T> &attribute) {
    auto values = mesh.attributes().get(attribute);
    if (!values) {
        return Err("Geometry needs the mesh's " + geometry::describe(attribute.key()));
    }
    return Ok(values.unwrap());
}

template <typename Row> bool finite(const std::vector<Row> &rows) {
    return std::all_of(rows.begin(), rows.end(), [](const Row &row) { return row.allFinite(); });
}

/// The corner columns every geometry kind reads.
struct CornerColumns {
    const std::vector<Eigen::Vector3f> *normal{};
    const std::vector<Eigen::Vector2f> *uv0{};
    const std::vector<Eigen::Vector4f> *tangent{};
};

Result<CornerColumns, std::string> cornerColumns(const SurfaceMesh &mesh) {
    auto normal = column(mesh, attributes::normal);
    if (!normal) {
        return Err(std::move(normal).unwrap_err());
    }
    auto uv0 = column(mesh, attributes::uv0);
    if (!uv0) {
        return Err(std::move(uv0).unwrap_err());
    }
    auto tangent = column(mesh, attributes::tangent);
    if (!tangent) {
        return Err(std::move(tangent).unwrap_err());
    }
    const CornerColumns columns{&normal.unwrap().get(), &uv0.unwrap().get(), &tangent.unwrap().get()};
    if (!finite(mesh.positions()) || !finite(*columns.normal) || !finite(*columns.uv0) || !finite(*columns.tangent)) {
        return Err("Geometry positions, normals, uvs and tangents must be finite");
    }
    if (std::any_of(columns.tangent->begin(), columns.tangent->end(),
                    [](const Eigen::Vector4f &tangent) { return std::abs(tangent.w()) != 1.0F; })) {
        return Err("Geometry tangent w must be +1 or -1");
    }
    return Ok(columns);
}

/// The joint influences of the points the faces reference.
struct Influences {
    const std::vector<Eigen::Vector4i> *joints{};
    const std::vector<Eigen::Vector4f> *weights{};
};

Result<Influences, std::string> influences(const SurfaceMesh &mesh) {
    auto joints = column(mesh, attributes::joint_indices);
    if (!joints) {
        return Err(std::move(joints).unwrap_err());
    }
    auto weights = column(mesh, attributes::joint_weights);
    if (!weights) {
        return Err(std::move(weights).unwrap_err());
    }
    for (const geometry::PointIndex point : mesh.cornerPoints()) {
        const Eigen::Vector4f &weight = weights.unwrap().get()[point.value];
        if (!weight.allFinite() || (weight.array() < 0.0F).any() ||
            (joints.unwrap().get()[point.value].array() < 0).any()) {
            return Err("Skin weights must be finite and non-negative, and joint indices non-negative");
        }
        if (std::abs(weight.sum() - 1.0F) > skin_weight_tolerance) {
            return Err("Skin weights of point " + std::to_string(point.value) + " sum to " +
                       std::to_string(weight.sum()) + ", not one");
        }
    }
    return Ok(Influences{&joints.unwrap().get(), &weights.unwrap().get()});
}

u32 bits(f32 value) {
    u32 result = 0;
    std::memcpy(&result, &value, sizeof(result));
    return result;
}

/// The point and the bit patterns of the corner's normal, uv0 and tangent.
using CornerKey = std::array<u32, 10>;

struct CornerKeyHash {
    usize operator()(const CornerKey &key) const {
        usize seed = 0;
        for (const u32 value : key) {
            hashCombine(seed, value);
        }
        return seed;
    }
};

Result<Geometry, std::string> makeTerrain(const GeometryDesc &desc) {
    if (desc.terrain == nullptr || desc.mesh != nullptr) {
        return Err("Terrain geometry requires a patch and no mesh");
    }
    if (desc.usage != GeometryUsage::Static) {
        return Err("Only a static mesh geometry can be dynamic");
    }
    auto valid = validateTerrainPatch(*desc.terrain);
    if (!valid) {
        return Err(std::move(valid).unwrap_err());
    }
    Geometry geometry;
    geometry.kind = GeometryKind::Terrain;
    geometry.sections = {{0, terrainGridIndexCount(desc.terrain->resolution), 0}};
    geometry.bounds = terrainPatchBounds(*desc.terrain);
    geometry.terrain = desc.terrain;
    return Ok(std::move(geometry));
}

} // namespace

Result<Geometry, std::string> makeGeometry(const GeometryDesc &desc) {
    if (desc.kind == GeometryKind::Terrain) {
        return makeTerrain(desc);
    }
    if (desc.kind != GeometryKind::StaticMesh && desc.kind != GeometryKind::SkinnedMesh) {
        return Err("Unknown geometry kind");
    }
    if (desc.terrain != nullptr) {
        return Err("Only a terrain geometry has a terrain patch");
    }
    if (desc.mesh == nullptr || desc.mesh->faceCount() == 0) {
        return Err("Geometry requires a mesh with faces");
    }
    if (desc.usage == GeometryUsage::Dynamic && desc.kind != GeometryKind::StaticMesh) {
        return Err("Only a static mesh geometry can be dynamic");
    }
    const SurfaceMesh &mesh = *desc.mesh;
    auto corners = cornerColumns(mesh);
    if (!corners) {
        return Err(std::move(corners).unwrap_err());
    }
    Option<Influences> skin;
    if (desc.kind == GeometryKind::SkinnedMesh) {
        auto found = influences(mesh);
        if (!found) {
            return Err(std::move(found).unwrap_err());
        }
        skin = std::move(found).unwrap();
    }
    std::vector<u32> face_slots(mesh.faceCount(), 0);
    if (mesh.attributes().has(attributes::material_slot.name)) {
        auto slots = column(mesh, attributes::material_slot);
        if (!slots) {
            return Err(std::move(slots).unwrap_err());
        }
        face_slots = slots.unwrap().get();
    }
    std::map<u32, std::vector<FaceIndex>> slot_faces;
    for (const FaceIndex face : mesh.faces()) {
        slot_faces[face_slots[face.value]].push_back(face);
    }

    const CornerColumns &columns = corners.unwrap();
    Geometry geometry{desc.kind, desc.mesh, {}, {}, {}, {}, desc.usage, 0};
    std::unordered_map<CornerKey, u32, CornerKeyHash> representative;
    for (const auto &[slot, faces] : slot_faces) {
        const u32 first_index = static_cast<u32>(geometry.indices.size());
        for (const FaceIndex face : faces) {
            for (const std::array<CornerIndex, 3> &triangle : mesh.faceTriangles(face)) {
                for (const CornerIndex corner : triangle) {
                    const u32 point = mesh.cornerPoint(corner).value;
                    const Eigen::Vector3f &n = (*columns.normal)[corner.value];
                    const Eigen::Vector2f &t = (*columns.uv0)[corner.value];
                    const Eigen::Vector4f &g = (*columns.tangent)[corner.value];
                    const CornerKey key{point,       bits(n.x()), bits(n.y()), bits(n.z()), bits(t.x()),
                                        bits(t.y()), bits(g.x()), bits(g.y()), bits(g.z()), bits(g.w())};
                    geometry.indices.push_back(representative.emplace(key, corner.value).first->second);
                    const Eigen::Vector3f &position = mesh.positions()[point];
                    geometry.bounds.extend(position);
                    if (!skin) {
                        continue;
                    }
                    for (Eigen::Index influence = 0; influence < 4; ++influence) {
                        if ((*skin->weights)[point][influence] == 0.0F) {
                            continue;
                        }
                        const auto joint = static_cast<u32>((*skin->joints)[point][influence]);
                        if (joint >= geometry.joint_bounds.size()) {
                            geometry.joint_bounds.resize(joint + 1);
                        }
                        geometry.joint_bounds[joint].extend(position);
                    }
                }
            }
        }
        geometry.sections.push_back({first_index, static_cast<u32>(geometry.indices.size()) - first_index, slot});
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

Result<Unit, std::string> GeometryTable::write(GeometryHandle handle, std::shared_ptr<const SurfaceMesh> mesh) {
    const ConstOptionRef<Row> row = rows_.find(handle);
    if (!row) {
        return Err("Table handle is stale or invalid");
    }
    auto geometry = writeGeometry(row->get().value, std::move(mesh));
    if (!geometry) {
        return Err(std::move(geometry).unwrap_err());
    }
    return rows_.overwrite(handle, std::move(geometry).unwrap());
}

Result<Unit, std::string> GeometryTable::validate() const {
    auto table = rows_.validate();
    if (!table) {
        return table;
    }
    for (const Row &row : rows_.rows()) {
        auto valid = validateGeometry(row.value);
        if (!valid) {
            return Err("Geometry row is invalid: " + valid.unwrap_err());
        }
    }
    return Ok(unit);
}

Result<Geometry, std::string> writeGeometry(const Geometry &current, std::shared_ptr<const SurfaceMesh> mesh) {
    if (current.usage != GeometryUsage::Dynamic) {
        return Err("Only a dynamic geometry can be written in place");
    }
    // Device mirrors gather points to corners and redo the gather only when the positions change, so a write must keep
    // which point each corner has.
    if (mesh == nullptr || mesh->cornerPoints() != current.mesh->cornerPoints()) {
        return Err("A geometry write must keep the mesh's corners; a topology change is a new revision");
    }
    auto geometry = makeGeometry({current.kind, std::move(mesh), current.usage});
    if (!geometry) {
        return Err(std::move(geometry).unwrap_err());
    }
    if (geometry.unwrap().sections != current.sections) {
        return Err("A geometry write must keep the sections; a material slot change is a new revision");
    }
    geometry.unwrap().writes = current.writes + 1;
    return geometry;
}

Result<Unit, std::string> validateGeometry(const Geometry &geometry) {
    auto rebuilt = makeGeometry({geometry.kind, geometry.mesh, geometry.usage, geometry.terrain});
    if (!rebuilt) {
        return Err(std::move(rebuilt).unwrap_err());
    }
    if (geometry.usage == GeometryUsage::Static && geometry.writes != 0) {
        return Err("a static geometry was written in place");
    }
    if (rebuilt.unwrap().indices != geometry.indices || rebuilt.unwrap().sections != geometry.sections) {
        return Err("its indices or sections are stale");
    }
    const auto same = [](const Eigen::AlignedBox3f &left, const Eigen::AlignedBox3f &right) {
        return left.isEmpty() == right.isEmpty() &&
               (left.isEmpty() || (left.min() == right.min() && left.max() == right.max()));
    };
    const std::vector<Eigen::AlignedBox3f> &joints = rebuilt.unwrap().joint_bounds;
    if (!same(rebuilt.unwrap().bounds, geometry.bounds) || joints.size() != geometry.joint_bounds.size() ||
        !std::equal(joints.begin(), joints.end(), geometry.joint_bounds.begin(), same)) {
        return Err("its bounds are stale");
    }
    return Ok(unit);
}

} // namespace vernon::render

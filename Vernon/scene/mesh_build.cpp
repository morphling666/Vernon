#include "scene/mesh_build.h"

#include "geometry/algorithm/compute_normals.h"
#include "geometry/algorithm/generate_tangents.h"
#include "geometry/algorithm/unwrap_uvs.h"

namespace vernon {
namespace {

namespace attributes = geometry::attributes;
using geometry::MeshRequirement;
using geometry::SurfaceMesh;

std::vector<MeshRequirement> requirements(render::GeometryKind kind) {
    std::string consumer = "StaticMesh geometry";
    std::vector<geometry::AttributeKey> keys{attributes::position.key(), attributes::normal.key(),
                                             attributes::uv0.key(), attributes::tangent.key()};
    if (kind == render::GeometryKind::SkinnedMesh) {
        consumer = "SkinnedMesh geometry";
        keys.push_back(attributes::joint_indices.key());
        keys.push_back(attributes::joint_weights.key());
    }
    std::vector<MeshRequirement> result;
    for (geometry::AttributeKey &key : keys) {
        result.push_back({std::move(key), consumer});
    }
    return result;
}

/// Divides the joint weights of every point a face references by their sum.
Result<Unit, std::string> normalizeWeights(SurfaceMesh &mesh) {
    std::vector<bool> referenced(mesh.pointCount(), false);
    for (const geometry::PointIndex point : mesh.cornerPoints()) {
        referenced[point.value] = true;
    }
    auto weights = mesh.attributes().writable(attributes::joint_weights);
    if (!weights) {
        return Err(std::move(weights).unwrap_err());
    }
    std::vector<Eigen::Vector4f> &values = weights.unwrap().get();
    for (u32 point = 0; point < values.size(); ++point) {
        if (!referenced[point]) {
            continue;
        }
        const f32 sum = values[point].sum();
        if (!(sum > 0.0F) || (values[point].array() < 0.0F).any()) {
            return Err("point " + std::to_string(point) + " has negative joint weights or none");
        }
        values[point] /= sum;
    }
    return Ok(unit);
}

} // namespace

const geometry::MeshOperatorRegistry &defaultMeshOperators() {
    static const geometry::MeshOperatorRegistry operators = [] {
        geometry::MeshOperatorRegistry registry;
        registry.add(std::make_shared<geometry::ComputeNormals>(static_cast<f32>(EIGEN_PI) / 3.0F))
            .expect("ComputeNormals is the only normal producer");
        registry.add(std::make_shared<geometry::UnwrapUVs>()).expect("UnwrapUVs is the only uv0 producer");
        registry.add(std::make_shared<geometry::GenerateTangents>())
            .expect("GenerateTangents is the only tangent producer");
        return registry;
    }();
    return operators;
}

Result<render::GeometryDesc, std::string> buildMesh(SurfaceMesh mesh, const geometry::MeshOperatorRegistry &operators,
                                                    render::GeometryUsage usage) {
    const bool has_joints = mesh.attributes().has(attributes::joint_indices.name);
    if (has_joints != mesh.attributes().has(attributes::joint_weights.name)) {
        return Err("a mesh has joint indices exactly when it has joint weights");
    }
    const render::GeometryKind kind = has_joints ? render::GeometryKind::SkinnedMesh : render::GeometryKind::StaticMesh;
    auto resolved = operators.resolve(mesh, requirements(kind));
    if (!resolved) {
        return Err(std::move(resolved).unwrap_err());
    }
    if (kind == render::GeometryKind::SkinnedMesh) {
        auto normalized = normalizeWeights(mesh);
        if (!normalized) {
            return Err(std::move(normalized).unwrap_err());
        }
    }
    return Ok(render::GeometryDesc{kind, std::make_shared<const SurfaceMesh>(std::move(mesh)), usage});
}

Result<MeshHandle, std::string> addMesh(SurfaceMesh mesh, render::GeometryUsage usage) {
    auto desc = buildMesh(std::move(mesh), defaultMeshOperators(), usage);
    if (!desc) {
        return Err(std::move(desc).unwrap_err());
    }
    return MeshRegistry::global().add(desc.unwrap());
}

} // namespace vernon

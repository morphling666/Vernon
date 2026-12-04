#include "model/mesh_build.h"

#include "geometry/algorithm/compute_normals.h"
#include "geometry/algorithm/generate_tangents.h"
#include "geometry/algorithm/unwrap_uvs.h"
#include "render/scene/mesh_geometry.h"

namespace vernon {
namespace {

namespace attributes = geometry::attributes;
using geometry::MeshRequirement;
using geometry::SurfaceMesh;

std::vector<MeshRequirement> requirements(render::GeometryKindId kind) {
    std::vector<MeshRequirement> result;
    for (geometry::AttributeKey &key : kind->meshAttributes()) {
        result.push_back({std::move(key), kind->name() + " geometry"});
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

geometry::MeshOperatorRegistry meshOperators(f32 crease_angle) {
    geometry::MeshOperatorRegistry registry;
    registry.add(std::make_shared<geometry::ComputeNormals>(crease_angle))
        .expect("ComputeNormals is the only normal producer");
    registry.add(std::make_shared<geometry::UnwrapUVs>()).expect("UnwrapUVs is the only uv0 producer");
    registry.add(std::make_shared<geometry::GenerateTangents>())
        .expect("GenerateTangents is the only tangent producer");
    return registry;
}

const geometry::MeshOperatorRegistry &defaultMeshOperators() {
    static const geometry::MeshOperatorRegistry operators = meshOperators(static_cast<f32>(EIGEN_PI) / 3.0F);
    return operators;
}

Result<render::GeometryDesc, std::string> buildMesh(SurfaceMesh mesh, const geometry::MeshOperatorRegistry &operators,
                                                    render::GeometryUsage usage) {
    const bool has_joints = mesh.attributes().has(attributes::joint_indices.name);
    if (has_joints != mesh.attributes().has(attributes::joint_weights.name)) {
        return Err("a mesh has joint indices exactly when it has joint weights");
    }
    const render::GeometryKindId kind = has_joints ? render::skinnedMeshKind() : render::staticMeshKind();
    auto resolved = operators.resolve(mesh, requirements(kind));
    if (!resolved) {
        return Err(std::move(resolved).unwrap_err());
    }
    if (has_joints) {
        auto normalized = normalizeWeights(mesh);
        if (!normalized) {
            return Err(std::move(normalized).unwrap_err());
        }
    }
    return Ok(
        render::GeometryDesc{kind, render::meshInput(std::make_shared<const SurfaceMesh>(std::move(mesh))), usage});
}

Result<render::Geometry, std::string> buildGeometry(SurfaceMesh mesh, render::GeometryUsage usage) {
    auto desc = buildMesh(std::move(mesh), defaultMeshOperators(), usage);
    if (!desc) {
        return Err(std::move(desc).unwrap_err());
    }
    return render::makeGeometry(desc.unwrap());
}

Result<render::Geometry, std::string> buildDeformedGeometry(SurfaceMesh mesh, geometry::MeshEmbedding embedding) {
    auto resolved = defaultMeshOperators().resolve(mesh, requirements(render::deformedMeshKind()));
    if (!resolved) {
        return Err(std::move(resolved).unwrap_err());
    }
    return render::makeGeometry(
        render::deformedMeshGeometry(std::make_shared<const SurfaceMesh>(std::move(mesh)), std::move(embedding)));
}

Result<render::Geometry, std::string> buildParticleGeometry(SurfaceMesh mesh, std::vector<u32> owners, u32 particles) {
    auto resolved = defaultMeshOperators().resolve(mesh, requirements(render::particleMeshKind()));
    if (!resolved) {
        return Err(std::move(resolved).unwrap_err());
    }
    return render::makeGeometry(render::particleMeshGeometry(std::make_shared<const SurfaceMesh>(std::move(mesh)),
                                                             std::move(owners), particles));
}

} // namespace vernon

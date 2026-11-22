#include "render/scene/mesh_geometry.h"

#include "render/scene/builtin_geometry_kinds.h"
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

constexpr const char *static_mesh_name = "frontend.python.engine.render.shader.geometry:StaticMesh";
constexpr const char *skinned_mesh_name = "frontend.python.engine.render.shader.geometry:SkinnedMesh";
constexpr const char *deformed_mesh_name = "frontend.python.engine.render.shader.geometry:DeformedMesh";
constexpr const char *particle_mesh_name = "frontend.python.engine.render.shader.geometry:ParticleMesh";
constexpr const char *mesh_surface_data_name = "frontend.python.engine.render.shader.geometry:MeshSurfaceData";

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

/// The corner columns every mesh kind reads.
struct CornerColumns {
    const std::vector<Eigen::Vector3f> *normal{};
    const std::vector<Eigen::Vector2f> *uv0{};
    const std::vector<Eigen::Vector4f> *tangent{};
    /// Null for a mesh without vertex colors.
    const std::vector<Eigen::Vector4f> *color0{};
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
    CornerColumns columns{&normal.unwrap().get(), &uv0.unwrap().get(), &tangent.unwrap().get()};
    if (auto color0 = mesh.attributes().get(attributes::color0)) {
        columns.color0 = &color0.unwrap().get();
    }
    if (!finite(mesh.positions()) || !finite(*columns.normal) || !finite(*columns.uv0) || !finite(*columns.tangent) ||
        (columns.color0 != nullptr && !finite(*columns.color0))) {
        return Err("Geometry positions, normals, uvs, tangents and colors must be finite");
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

/// The point and the bit patterns of the corner's normal, uv0, tangent and color0.
using CornerKey = std::array<u32, 14>;

struct CornerKeyHash {
    usize operator()(const CornerKey &key) const {
        usize seed = 0;
        for (const u32 value : key) {
            hashCombine(seed, value);
        }
        return seed;
    }
};

class MeshKind : public GeometryKind {
public:
    MeshKind(std::string geometry, bool skinned)
        : GeometryKind(std::move(geometry), mesh_surface_data_name), skinned_(skinned) {}

    Result<GeometryContent, std::string> make(const GeometryInput &input) const override {
        const auto *mesh_input = dynamic_cast<const MeshInput *>(&input);
        if (mesh_input == nullptr) {
            return Err(name() + " geometry is made of a MeshInput");
        }
        if (mesh_input->mesh == nullptr || mesh_input->mesh->faceCount() == 0) {
            return Err("Geometry requires a mesh with faces");
        }
        const SurfaceMesh &mesh = *mesh_input->mesh;
        auto corners = cornerColumns(mesh);
        if (!corners) {
            return Err(std::move(corners).unwrap_err());
        }
        Option<Influences> skin;
        if (skinned_) {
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
        GeometryContent content;
        auto payload = std::make_shared<MeshPayload>();
        std::unordered_map<CornerKey, u32, CornerKeyHash> representative;
        representative.reserve(mesh.cornerCount());
        payload->indices.reserve(3 * (mesh.cornerCount() - (2 * mesh.faceCount())));
        std::vector<std::array<CornerIndex, 3>> triangles;
        for (const auto &[slot, faces] : slot_faces) {
            const u32 first_index = static_cast<u32>(payload->indices.size());
            for (const FaceIndex face : faces) {
                triangles.clear();
                mesh.appendFaceTriangles(face, triangles);
                for (const std::array<CornerIndex, 3> &triangle : triangles) {
                    for (const CornerIndex corner : triangle) {
                        const u32 point = mesh.cornerPoint(corner).value;
                        const Eigen::Vector3f &n = (*columns.normal)[corner.value];
                        const Eigen::Vector2f &t = (*columns.uv0)[corner.value];
                        const Eigen::Vector4f &g = (*columns.tangent)[corner.value];
                        const Eigen::Vector4f c =
                            columns.color0 != nullptr ? (*columns.color0)[corner.value] : Eigen::Vector4f::Ones();
                        const CornerKey key{point,       bits(n.x()), bits(n.y()), bits(n.z()), bits(t.x()),
                                            bits(t.y()), bits(g.x()), bits(g.y()), bits(g.z()), bits(g.w()),
                                            bits(c.x()), bits(c.y()), bits(c.z()), bits(c.w())};
                        payload->indices.push_back(representative.emplace(key, corner.value).first->second);
                        const Eigen::Vector3f &position = mesh.positions()[point];
                        content.bounds.Union(position);
                        if (!skin) {
                            continue;
                        }
                        for (Eigen::Index influence = 0; influence < 4; ++influence) {
                            if ((*skin->weights)[point][influence] == 0.0F) {
                                continue;
                            }
                            const auto joint = static_cast<u32>((*skin->joints)[point][influence]);
                            if (joint >= payload->joint_bounds.size()) {
                                payload->joint_bounds.resize(joint + 1);
                            }
                            payload->joint_bounds[joint].Union(position);
                        }
                    }
                }
            }
            content.sections.push_back({first_index, static_cast<u32>(payload->indices.size()) - first_index, slot});
        }
        content.payload = std::move(payload);
        return Ok(std::move(content));
    }

    bool samePayload(const GeometryPayload *left, const GeometryPayload *right) const override {
        const auto *first = dynamic_cast<const MeshPayload *>(left);
        const auto *second = dynamic_cast<const MeshPayload *>(right);
        return first != nullptr && second != nullptr && first->indices == second->indices &&
               first->joint_bounds == second->joint_bounds;
    }

    std::vector<geometry::AttributeKey> meshAttributes() const override {
        std::vector<geometry::AttributeKey> keys{attributes::position.key(), attributes::normal.key(),
                                                 attributes::uv0.key(), attributes::tangent.key()};
        if (skinned_) {
            keys.push_back(attributes::joint_indices.key());
            keys.push_back(attributes::joint_weights.key());
        }
        return keys;
    }

private:
    bool skinned_;
};

class StaticMeshKind final : public MeshKind {
public:
    StaticMeshKind() : MeshKind(static_mesh_name, false) {}

    bool dynamic() const override { return true; }

    Result<Unit, std::string> checkWrite(const Geometry &current, const Geometry &next) const override {
        // Device mirrors gather points to corners and redo the gather only when the positions change, so a write must
        // keep which point each corner has.
        const std::shared_ptr<const SurfaceMesh> before = geometryMesh(current);
        const std::shared_ptr<const SurfaceMesh> after = geometryMesh(next);
        if (before == nullptr || after == nullptr || after->cornerPoints() != before->cornerPoints()) {
            return Err("A geometry write must keep the mesh's corners; a topology change is a new revision");
        }
        if (next.sections != current.sections) {
            return Err("A geometry write must keep the sections; a material slot change is a new revision");
        }
        return Ok(unit);
    }
};

class SkinnedMeshKind final : public MeshKind {
public:
    SkinnedMeshKind() : MeshKind(skinned_mesh_name, true) {}

    Result<geometry::AxisAlignedBound3f, std::string> kindDataBounds(const Geometry &geometry,
                                                                     const GeometryKindData *kind_data) const override {
        const auto *pose = dynamic_cast<const SkinPose *>(kind_data);
        if (pose == nullptr) {
            return Err(name() + " geometry is drawn with a SkinPose");
        }
        const auto payload = geometry.payloadAs<MeshPayload>();
        if (!payload) {
            return Err(name() + " geometry has no mesh payload");
        }
        const std::vector<geometry::AxisAlignedBound3f> &joint_bounds = payload->get().joint_bounds;
        if (pose->jointCount() < joint_bounds.size()) {
            return Err("Pose has " + std::to_string(pose->jointCount()) + " joints but the geometry weights " +
                       std::to_string(joint_bounds.size()));
        }
        geometry::AxisAlignedBound3f bounds;
        for (u32 joint = 0; joint < joint_bounds.size(); ++joint) {
            const geometry::AxisAlignedBound3f &box = joint_bounds[joint];
            if (!box.valid()) {
                continue;
            }
            const Eigen::Map<const Eigen::Matrix<f32, 4, 4, Eigen::RowMajor>> bone(pose->bones.data() + (joint * 16));
            bounds.Union(box.getTransformed(Eigen::Matrix4f(bone)));
        }
        return Ok(bounds);
    }
};

class DeformedMeshKind final : public MeshKind {
public:
    DeformedMeshKind() : MeshKind(deformed_mesh_name, false) {}

    Result<GeometryContent, std::string> make(const GeometryInput &input) const override {
        const auto *deformed = dynamic_cast<const DeformedMeshInput *>(&input);
        if (deformed == nullptr) {
            return Err(name() + " geometry is made of a DeformedMeshInput");
        }
        auto content = MeshKind::make(input);
        if (!content) {
            return content;
        }
        const geometry::MeshEmbedding &embedding = deformed->embedding;
        if (auto valid = embedding.validate(); !valid) {
            return Err("Geometry embedding: " + std::move(valid).unwrap_err());
        }
        if (embedding.pointCount() != deformed->mesh->pointCount()) {
            return Err("Geometry embeds " + std::to_string(embedding.pointCount()) + " points, not its mesh's " +
                       std::to_string(deformed->mesh->pointCount()));
        }
        auto payload = std::make_shared<DeformedMeshPayload>();
        static_cast<MeshPayload &>(*payload) = *std::static_pointer_cast<const MeshPayload>(content.unwrap().payload);
        for (usize point = 0; point < embedding.pointCount(); ++point) {
            payload->offset_reach = std::max(payload->offset_reach, embedding.offsets[point].norm());
            payload->extrapolation = std::max(payload->extrapolation, -embedding.weights[point].cwiseMin(0.0F).sum());
        }
        content.unwrap().payload = std::move(payload);
        return content;
    }

    bool samePayload(const GeometryPayload *left, const GeometryPayload *right) const override {
        const auto *first = dynamic_cast<const DeformedMeshPayload *>(left);
        const auto *second = dynamic_cast<const DeformedMeshPayload *>(right);
        return first != nullptr && second != nullptr && MeshKind::samePayload(left, right) &&
               first->offset_reach == second->offset_reach && first->extrapolation == second->extrapolation;
    }

    Result<geometry::AxisAlignedBound3f, std::string> kindDataBounds(const Geometry &geometry,
                                                                     const GeometryKindData *kind_data) const override {
        const auto *pose = dynamic_cast<const DeformedPose *>(kind_data);
        if (pose == nullptr) {
            return Err(name() + " geometry is drawn with a DeformedPose");
        }
        const auto input = geometry.inputAs<DeformedMeshInput>();
        const auto payload = geometry.payloadAs<DeformedMeshPayload>();
        if (!input || !payload) {
            return Err(name() + " geometry has no embedding");
        }
        if (pose->particles.size() != input->get().embedding.particles) {
            return Err("Pose has " + std::to_string(pose->particles.size()) + " particles but the geometry embeds in " +
                       std::to_string(input->get().embedding.particles));
        }
        geometry::AxisAlignedBound3f bounds(pose->particles.begin(), pose->particles.end());
        // A blend with negative weights lies at most their sum times the box's diagonal, twice, outside the box.
        const f32 reach = payload->get().offset_reach + (2.0F * payload->get().extrapolation * bounds.sizes().norm());
        return Ok(geometry::AxisAlignedBound3f(bounds.minVertex() - Eigen::Vector3f::Constant(reach),
                                               bounds.maxVertex() + Eigen::Vector3f::Constant(reach)));
    }
};

class ParticleMeshKind final : public MeshKind {
public:
    ParticleMeshKind() : MeshKind(particle_mesh_name, false) {}

    Result<GeometryContent, std::string> make(const GeometryInput &input) const override {
        const auto *particled = dynamic_cast<const ParticleMeshInput *>(&input);
        if (particled == nullptr) {
            return Err(name() + " geometry is made of a ParticleMeshInput");
        }
        auto content = MeshKind::make(input);
        if (!content) {
            return content;
        }
        if (particled->owners.size() != particled->mesh->pointCount()) {
            return Err("Geometry names the particles of " + std::to_string(particled->owners.size()) +
                       " points, not its mesh's " + std::to_string(particled->mesh->pointCount()));
        }
        if (std::any_of(particled->owners.begin(), particled->owners.end(),
                        [&](u32 owner) { return owner >= particled->particles; })) {
            return Err("Geometry names a particle past its " + std::to_string(particled->particles));
        }
        auto payload = std::make_shared<ParticleMeshPayload>();
        static_cast<MeshPayload &>(*payload) = *std::static_pointer_cast<const MeshPayload>(content.unwrap().payload);
        for (const Eigen::Vector3f &offset : particled->mesh->positions()) {
            payload->offset_reach = std::max(payload->offset_reach, offset.norm());
        }
        content.unwrap().payload = std::move(payload);
        return content;
    }

    bool samePayload(const GeometryPayload *left, const GeometryPayload *right) const override {
        const auto *first = dynamic_cast<const ParticleMeshPayload *>(left);
        const auto *second = dynamic_cast<const ParticleMeshPayload *>(right);
        return first != nullptr && second != nullptr && MeshKind::samePayload(left, right) &&
               first->offset_reach == second->offset_reach;
    }

    Result<geometry::AxisAlignedBound3f, std::string> kindDataBounds(const Geometry &geometry,
                                                                     const GeometryKindData *kind_data) const override {
        const auto *pose = dynamic_cast<const DeformedPose *>(kind_data);
        if (pose == nullptr) {
            return Err(name() + " geometry is drawn with a DeformedPose");
        }
        const auto input = geometry.inputAs<ParticleMeshInput>();
        const auto payload = geometry.payloadAs<ParticleMeshPayload>();
        if (!input || !payload) {
            return Err(name() + " geometry has no particles");
        }
        if (pose->particles.size() != input->get().particles) {
            return Err("Pose has " + std::to_string(pose->particles.size()) + " particles but the geometry draws " +
                       std::to_string(input->get().particles));
        }
        geometry::AxisAlignedBound3f bounds(pose->particles.begin(), pose->particles.end());
        const f32 reach = payload->get().offset_reach;
        return Ok(geometry::AxisAlignedBound3f(bounds.minVertex() - Eigen::Vector3f::Constant(reach),
                                               bounds.maxVertex() + Eigen::Vector3f::Constant(reach)));
    }
};

GeometryKindId builtin(const char *name) { return geometryKind(name).expect("built-in kinds are registered"); }

} // namespace

namespace detail {

std::unique_ptr<const GeometryKind> makeStaticMeshKind() { return std::make_unique<StaticMeshKind>(); }
std::unique_ptr<const GeometryKind> makeSkinnedMeshKind() { return std::make_unique<SkinnedMeshKind>(); }
std::unique_ptr<const GeometryKind> makeDeformedMeshKind() { return std::make_unique<DeformedMeshKind>(); }
std::unique_ptr<const GeometryKind> makeParticleMeshKind() { return std::make_unique<ParticleMeshKind>(); }

} // namespace detail

Result<Unit, std::string> DeformedPose::validate() const {
    if (particles.empty() ||
        !std::all_of(particles.begin(), particles.end(), [](const Eigen::Vector3f &p) { return p.allFinite(); })) {
        return Err(std::string("A deformed pose must be finite particles"));
    }
    return Ok(unit);
}

Result<Unit, std::string> SkinPose::validate() const {
    if (bones.empty() || bones.size() % 16 != 0 ||
        !std::all_of(bones.begin(), bones.end(), [](f32 value) { return std::isfinite(value); })) {
        return Err("A skin pose must be finite 4x4 joint matrices");
    }
    return Ok(unit);
}

GeometryKindId staticMeshKind() {
    static const GeometryKindId kind = builtin(static_mesh_name);
    return kind;
}

GeometryKindId skinnedMeshKind() {
    static const GeometryKindId kind = builtin(skinned_mesh_name);
    return kind;
}

GeometryKindId deformedMeshKind() {
    static const GeometryKindId kind = builtin(deformed_mesh_name);
    return kind;
}

GeometryKindId particleMeshKind() {
    static const GeometryKindId kind = builtin(particle_mesh_name);
    return kind;
}

std::shared_ptr<const MeshInput> meshInput(std::shared_ptr<const SurfaceMesh> mesh) {
    return std::make_shared<const MeshInput>(std::move(mesh));
}

GeometryDesc meshGeometry(std::shared_ptr<const SurfaceMesh> mesh, GeometryUsage usage) {
    return {staticMeshKind(), meshInput(std::move(mesh)), usage};
}

GeometryDesc skinnedMeshGeometry(std::shared_ptr<const SurfaceMesh> mesh) {
    return {skinnedMeshKind(), meshInput(std::move(mesh)), GeometryUsage::Static};
}

GeometryDesc deformedMeshGeometry(std::shared_ptr<const SurfaceMesh> mesh, geometry::MeshEmbedding embedding) {
    return {deformedMeshKind(), std::make_shared<const DeformedMeshInput>(std::move(mesh), std::move(embedding)),
            GeometryUsage::Static};
}

GeometryDesc particleMeshGeometry(std::shared_ptr<const SurfaceMesh> mesh, std::vector<u32> owners, u32 particles) {
    return {particleMeshKind(),
            std::make_shared<const ParticleMeshInput>(std::move(mesh), std::move(owners), particles),
            GeometryUsage::Static};
}

std::shared_ptr<const SurfaceMesh> geometryMesh(const Geometry &geometry) {
    const auto input = geometry.inputAs<MeshInput>();
    return input ? input->get().mesh : nullptr;
}

} // namespace vernon::render

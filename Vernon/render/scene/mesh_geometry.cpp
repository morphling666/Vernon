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

bool sameBox(const Eigen::AlignedBox3f &left, const Eigen::AlignedBox3f &right) {
    return left.isEmpty() == right.isEmpty() &&
           (left.isEmpty() || (left.min() == right.min() && left.max() == right.max()));
}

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
        for (const auto &[slot, faces] : slot_faces) {
            const u32 first_index = static_cast<u32>(payload->indices.size());
            for (const FaceIndex face : faces) {
                for (const std::array<CornerIndex, 3> &triangle : mesh.faceTriangles(face)) {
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
                        content.bounds.extend(position);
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
                            payload->joint_bounds[joint].extend(position);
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
               first->joint_bounds.size() == second->joint_bounds.size() &&
               std::equal(first->joint_bounds.begin(), first->joint_bounds.end(), second->joint_bounds.begin(),
                          sameBox);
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

    Result<Eigen::AlignedBox3f, std::string> kindDataBounds(const Geometry &geometry,
                                                            const GeometryKindData *kind_data) const override {
        const auto *pose = dynamic_cast<const SkinPose *>(kind_data);
        if (pose == nullptr) {
            return Err(name() + " geometry is drawn with a SkinPose");
        }
        const auto payload = geometry.payloadAs<MeshPayload>();
        if (!payload) {
            return Err(name() + " geometry has no mesh payload");
        }
        const std::vector<Eigen::AlignedBox3f> &joint_bounds = payload->get().joint_bounds;
        if (pose->jointCount() < joint_bounds.size()) {
            return Err("Pose has " + std::to_string(pose->jointCount()) + " joints but the geometry weights " +
                       std::to_string(joint_bounds.size()));
        }
        Eigen::AlignedBox3f bounds;
        for (u32 joint = 0; joint < joint_bounds.size(); ++joint) {
            const Eigen::AlignedBox3f &box = joint_bounds[joint];
            if (box.isEmpty()) {
                continue;
            }
            const Eigen::Map<const Eigen::Matrix<f32, 4, 4, Eigen::RowMajor>> bone(pose->bones.data() + (joint * 16));
            // Corners of an affine image of a box bound it exactly, so the eight transformed corners suffice.
            for (u32 corner = 0; corner < 8; ++corner) {
                const Eigen::Vector3f point = box.corner(static_cast<Eigen::AlignedBox3f::CornerType>(corner));
                bounds.extend((bone.topLeftCorner<3, 3>() * point) + bone.topRightCorner<3, 1>());
            }
        }
        return Ok(bounds);
    }
};

GeometryKindId builtin(const char *name) { return geometryKind(name).expect("built-in kinds are registered"); }

} // namespace

namespace detail {

std::unique_ptr<const GeometryKind> makeStaticMeshKind() { return std::make_unique<StaticMeshKind>(); }
std::unique_ptr<const GeometryKind> makeSkinnedMeshKind() { return std::make_unique<SkinnedMeshKind>(); }

} // namespace detail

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

std::shared_ptr<const MeshInput> meshInput(std::shared_ptr<const SurfaceMesh> mesh) {
    return std::make_shared<const MeshInput>(std::move(mesh));
}

GeometryDesc meshGeometry(std::shared_ptr<const SurfaceMesh> mesh, GeometryUsage usage) {
    return {staticMeshKind(), meshInput(std::move(mesh)), usage};
}

GeometryDesc skinnedMeshGeometry(std::shared_ptr<const SurfaceMesh> mesh) {
    return {skinnedMeshKind(), meshInput(std::move(mesh)), GeometryUsage::Static};
}

std::shared_ptr<const SurfaceMesh> geometryMesh(const Geometry &geometry) {
    const auto input = geometry.inputAs<MeshInput>();
    return input ? input->get().mesh : nullptr;
}

} // namespace vernon::render

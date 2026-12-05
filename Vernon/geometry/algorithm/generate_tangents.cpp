#include "generate_tangents.h"

#include "utils/common.hpp"
#include <Eigen/Geometry>
#include <array>
#include <cstring>
#include <limits>
#include <unordered_map>

namespace vernon::geometry {
namespace {

/// \brief Lengyel's tangent frames (2001, "Computing Tangent Space Basis Vectors for an Arbitrary Mesh"): per slot,
/// the sums of the position derivatives along u and v of the triangles touching it, then Gram-Schmidt of the u sum
/// against the slot's normal. A slot is the corners with equal vertex, normal and uv.
class TangentAccumulator {
public:
    explicit TangentAccumulator(usize slots)
        : along_u_(slots, Eigen::Vector3f::Zero()), along_v_(slots, Eigen::Vector3f::Zero()) {}

    /// \brief triangles without uv area contribute nothing
    void addTriangle(const std::array<usize, 3> &slots, const std::array<Eigen::Vector3f, 3> &positions,
                     const std::array<Eigen::Vector2f, 3> &uvs) {
        const Eigen::Vector3f edge1 = positions[1] - positions[0];
        const Eigen::Vector3f edge2 = positions[2] - positions[0];
        const Eigen::Vector2f uv1 = uvs[1] - uvs[0];
        const Eigen::Vector2f uv2 = uvs[2] - uvs[0];
        const f32 determinant = (uv1.x() * uv2.y()) - (uv2.x() * uv1.y());
        if (determinant == 0.0F) {
            return;
        }
        const Eigen::Vector3f du = ((edge1 * uv2.y()) - (edge2 * uv1.y())) / determinant;
        const Eigen::Vector3f dv = ((edge2 * uv1.x()) - (edge1 * uv2.x())) / determinant;
        if (!du.allFinite() || !dv.allFinite()) {
            return;
        }
        for (const usize slot : slots) {
            along_u_[slot] += du;
            along_v_[slot] += dv;
        }
    }

    /// \brief xyz: unit and orthogonal to `normal`; w: +1 or -1 so that cross(normal, xyz) * w points toward
    /// increasing v. A slot no triangle maps to a uv area gets some tangent perpendicular to its normal, and a zero
    /// normal is taken as +z, so every result is a valid frame.
    Eigen::Vector4f tangent(usize slot, const Eigen::Vector3f &normal_row) const {
        const Eigen::Vector3f normal =
            normal_row.squaredNorm() > 0.0F ? normal_row.normalized() : Eigen::Vector3f::UnitZ();
        Eigen::Vector3f tangent = along_u_[slot] - (normal * normal.dot(along_u_[slot]));
        tangent =
            tangent.squaredNorm() > std::numeric_limits<f32>::min() ? tangent.normalized() : normal.unitOrthogonal();
        const f32 sign = normal.cross(tangent).dot(along_v_[slot]) < 0.0F ? -1.0F : 1.0F;
        return {tangent.x(), tangent.y(), tangent.z(), sign};
    }

private:
    std::vector<Eigen::Vector3f> along_u_;
    std::vector<Eigen::Vector3f> along_v_;
};

/// The point and the bit patterns of the corner's normal and uv0.
using SlotKey = std::array<u32, 6>;

struct SlotKeyHash {
    usize operator()(const SlotKey &key) const {
        usize seed = 0;
        for (const u32 value : key) {
            hashCombine(seed, value);
        }
        return seed;
    }
};

/// Equal floats have equal bits, but for the sign of zero.
u32 bits(f32 value) {
    const f32 positive_zero = value + 0.0F;
    u32 result = 0;
    std::memcpy(&result, &positive_zero, sizeof(result));
    return result;
}

} // namespace

std::vector<AttributeKey> GenerateTangents::reads() const {
    return {attributes::position.key(), attributes::normal.key(), attributes::uv0.key()};
}

std::vector<AttributeKey> GenerateTangents::writes() const { return {attributes::tangent.key()}; }

Result<Unit, std::string> GenerateTangents::run(SurfaceMesh &mesh) const {
    auto normals = mesh.attributes().get(attributes::normal);
    auto uvs = mesh.attributes().get(attributes::uv0);
    if (!normals) {
        return Err("GenerateTangents needs the " + describe(attributes::normal.key()) + " as Vector3f");
    }
    if (!uvs) {
        return Err("GenerateTangents needs the " + describe(attributes::uv0.key()) + " as Vector2f");
    }
    const std::vector<Eigen::Vector3f> &normal = normals.unwrap().get();
    const std::vector<Eigen::Vector2f> &uv = uvs.unwrap().get();
    const auto &positions = mesh.positions();

    std::unordered_map<SlotKey, usize, SlotKeyHash> slot_of;
    slot_of.reserve(mesh.cornerCount());
    std::vector<usize> slots(mesh.cornerCount());
    for (const CornerIndex corner : mesh.corners()) {
        const Eigen::Vector3f &n = normal[corner.value];
        const Eigen::Vector2f &t = uv[corner.value];
        const SlotKey key{
            mesh.cornerPoint(corner).value, bits(n.x()), bits(n.y()), bits(n.z()), bits(t.x()), bits(t.y())};
        slots[corner.value] = slot_of.emplace(key, slot_of.size()).first->second;
    }

    TangentAccumulator accumulator(slot_of.size());
    std::vector<std::array<CornerIndex, 3>> triangles;
    for (const FaceIndex face : mesh.faces()) {
        triangles.clear();
        mesh.appendFaceTriangles(face, triangles);
        for (const std::array<CornerIndex, 3> &corners : triangles) {
            std::array<usize, 3> triangle_slots{};
            std::array<Eigen::Vector3f, 3> triangle_positions;
            std::array<Eigen::Vector2f, 3> triangle_uvs;
            for (usize c = 0; c < 3; ++c) {
                triangle_slots[c] = slots[corners[c].value];
                triangle_positions[c] = positions[mesh.cornerPoint(corners[c]).value];
                triangle_uvs[c] = uv[corners[c].value];
            }
            accumulator.addTriangle(triangle_slots, triangle_positions, triangle_uvs);
        }
    }
    std::vector<Eigen::Vector4f> tangents(mesh.cornerCount());
    for (const CornerIndex corner : mesh.corners()) {
        tangents[corner.value] = accumulator.tangent(slots[corner.value], normal[corner.value]);
    }
    auto written = mesh.attributes().writable(attributes::tangent);
    if (!written) {
        return Err(std::move(written).unwrap_err());
    }
    written.unwrap().get() = std::move(tangents);
    return Ok(unit);
}

} // namespace vernon::geometry

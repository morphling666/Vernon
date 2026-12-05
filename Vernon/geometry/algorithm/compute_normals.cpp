#include "compute_normals.h"

#include <Eigen/Geometry>
#include <cmath>
#include <numeric>

namespace vernon::geometry {

namespace {

class CornerSets {
public:
    explicit CornerSets(usize count) : parent_(count) { std::iota(parent_.begin(), parent_.end(), 0U); }

    u32 find(u32 corner) {
        while (parent_[corner] != corner) {
            parent_[corner] = parent_[parent_[corner]];
            corner = parent_[corner];
        }
        return corner;
    }
    void join(u32 a, u32 b) { parent_[find(a)] = find(b); }

private:
    std::vector<u32> parent_;
};

/// The corner of `corner`'s face at `point`, one of the two ends of `corner`'s edge.
CornerIndex cornerAt(const SurfaceMesh &mesh, CornerIndex corner, PointIndex point) {
    return mesh.cornerPoint(corner) == point ? corner : mesh.cornerNext(corner);
}

f32 cornerAngle(const SurfaceMesh &mesh, const RadialEdgeAdjacency &adjacency, CornerIndex corner) {
    const auto &positions = mesh.positions();
    const Eigen::Vector3f &at = positions[mesh.cornerPoint(corner).value];
    const Eigen::Vector3f to_next = positions[mesh.cornerPoint(mesh.cornerNext(corner)).value] - at;
    const Eigen::Vector3f to_prev = positions[mesh.cornerPoint(adjacency.cornerPrev(corner)).value] - at;
    return std::atan2(to_next.cross(to_prev).norm(), to_next.dot(to_prev));
}

} // namespace

std::vector<AttributeKey> ComputeNormals::reads() const { return {attributes::position.key()}; }

std::vector<AttributeKey> ComputeNormals::writes() const { return {attributes::normal.key()}; }

Result<Unit, std::string> ComputeNormals::run(SurfaceMesh &mesh) const {
    // Degenerate faces keep a zero normal: they join no group and add nothing to one.
    std::vector<Eigen::Vector3f> face_normals(mesh.faceCount(), Eigen::Vector3f::Zero());
    for (const FaceIndex face : mesh.faces()) {
        const Eigen::Vector3f normal = mesh.faceNormal(face);
        if (normal.squaredNorm() > 0.0F) {
            face_normals[face.value] = normal.normalized();
        }
    }

    auto held = mesh.radialEdgeAdjacency();
    if (!held) {
        return Err(std::string("ComputeNormals navigates the radial-edge adjacency, which the mesh does not hold"));
    }
    const RadialEdgeAdjacency adjacency = held.unwrap();
    const f32 min_cosine = std::cos(max_smooth_angle_);
    CornerSets groups(mesh.cornerCount());
    for (const EdgeIndex edge : mesh.edges()) {
        const std::vector<CornerIndex> corners = adjacency.edgeCorners(edge).collect();
        for (usize i = 0; i < corners.size(); ++i) {
            for (usize j = i + 1; j < corners.size(); ++j) {
                const Eigen::Vector3f &a = face_normals[adjacency.cornerFace(corners[i]).value];
                const Eigen::Vector3f &b = face_normals[adjacency.cornerFace(corners[j]).value];
                if (a.squaredNorm() == 0.0F || b.squaredNorm() == 0.0F || a.dot(b) < min_cosine) {
                    continue;
                }
                for (const PointIndex end : mesh.edgePoints(edge)) {
                    groups.join(cornerAt(mesh, corners[i], end).value, cornerAt(mesh, corners[j], end).value);
                }
            }
        }
    }

    std::vector<Eigen::Vector3f> sums(mesh.cornerCount(), Eigen::Vector3f::Zero());
    for (const CornerIndex corner : mesh.corners()) {
        sums[groups.find(corner.value)] +=
            cornerAngle(mesh, adjacency, corner) * face_normals[adjacency.cornerFace(corner).value];
    }

    auto written = mesh.attributes().writable(attributes::normal);
    if (!written) {
        return Err(std::move(written).unwrap_err());
    }
    std::vector<Eigen::Vector3f> &normals = written.unwrap().get();
    for (const CornerIndex corner : mesh.corners()) {
        const Eigen::Vector3f &sum = sums[groups.find(corner.value)];
        const Eigen::Vector3f &face_normal = face_normals[adjacency.cornerFace(corner).value];
        if (sum.squaredNorm() > 0.0F) {
            normals[corner.value] = sum.normalized();
        } else if (face_normal.squaredNorm() > 0.0F) {
            normals[corner.value] = face_normal;
        } else {
            normals[corner.value] = Eigen::Vector3f::UnitZ();
        }
    }
    return Ok(unit);
}

} // namespace vernon::geometry

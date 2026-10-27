#ifndef VERNON_GEOMETRY_COMMON_MESH_TRIANGLE_HPP
#define VERNON_GEOMETRY_COMMON_MESH_TRIANGLE_HPP

#include "geometry/common/bound.hpp"

namespace vernon::geometry {

/// \brief A triangle of a triangle mesh or heightmap as collision sees it: corners ccw about its normal, the features
/// its corners, its edges (edge i runs from corner i to corner i + 1) and itself are in the surface's numbering, and
/// which edges are active. A contact normal may come from an active edge only: across an inactive one the surface is
/// flat or concave, so a convex shape touching it there touches the neighboring face too.
template <typename T> struct MeshTriangle {
    using Vector = Eigen::Vector3<T>;

    std::array<Vector, 3> corners;
    std::array<Feature, 3> vertex_features;
    std::array<Feature, 3> edge_features;
    Feature face;
    /// bit i for edge i
    u8 active_edges{0b111};

    /// \brief in double, since a float cross product tilts a sliver's normal far off its plane
    Vector normal() const {
        const Eigen::Vector3d origin = corners[0].template cast<f64>();
        return (corners[1].template cast<f64>() - origin)
            .cross(corners[2].template cast<f64>() - origin)
            .normalized()
            .template cast<T>();
    }
    bool edgeActive(int edge) const { return ((active_edges >> edge) & 1U) != 0; }
    /// \brief whether a contact on `feature` may take its normal from it rather than from the face
    bool active(const Feature &feature) const {
        for (int i = 0; i < 3; ++i) {
            if (feature == edge_features[i]) {
                return edgeActive(i);
            }
            if (feature == vertex_features[i]) {
                return edgeActive(i) || edgeActive((i + 2) % 3);
            }
        }
        return false;
    }

    SupportPoint<T, 3> support(const Vector &dir) const {
        u32 best = 0;
        for (u32 i = 1; i < 3; ++i) {
            if (dir.dot(corners[i]) > dir.dot(corners[best])) {
                best = i;
            }
        }
        return SupportPoint<T, 3>{corners[best], best};
    }
    /// \brief the feature holding the given corners, numbered 0 to 2
    Option<Feature> feature(const std::array<u32, 3> &points, usize count) const {
        if (count == 1) {
            return vertex_features[points[0]];
        }
        if (count == 2) {
            const u32 low = std::min(points[0], points[1]);
            const u32 high = std::max(points[0], points[1]);
            return edge_features[(low == 0 && high == 2) ? 2 : low];
        }
        return face;
    }
    SupportingFace<T> supportingFace(const Vector &) const {
        SupportingFace<T> result;
        for (int i = 0; i < 3; ++i) {
            result.add(corners[i], vertex_features[i], edge_features[i]);
        }
        result.feature = face;
        return result;
    }
    AxisAlignedBound3<T> aabb() const { return AxisAlignedBound3<T>(corners.begin(), corners.end()); }
};

/// \brief Whether the edge from `a` to `b` of a triangle with unit normal `normal` is active (see `MeshTriangle`),
/// given the corner `across` of the neighboring triangle opposite it and that triangle's unit normal: the surface must
/// turn convexly by more than `max_flat_cosine` there.
template <typename T>
bool edgeActive(const Eigen::Vector3<T> &normal, const Eigen::Vector3<T> &a, const Eigen::Vector3<T> &b,
                const Eigen::Vector3<T> &across, const Eigen::Vector3<T> &neighbor_normal) {
    constexpr T max_flat_cosine = static_cast<T>(0.996);
    const T scale = std::max({(b - a).norm(), (across - a).norm(), utils::epsilon<T>()});
    const bool convex = normal.dot(across - a) < -utils::epsilon<T>() * scale;
    return convex && normal.dot(neighbor_normal) < max_flat_cosine;
}

} // namespace vernon::geometry

#endif

#ifndef VERNON_GEOMETRY_COLLISION_CONTACT_MANIFOLD_HPP
#define VERNON_GEOMETRY_COLLISION_CONTACT_MANIFOLD_HPP

#include "geometry/common/common.hpp"

#include <vector>

namespace vernon::geometry {

/// \brief One point of contact between shape A and shape B, with the conventions of `CollisionResult` along its
/// manifold's normal: witness_b = witness_a - distance * normal, and each feature is the vertex, edge or face its
/// witness lies on (none on a smooth shape).
template <typename T> struct ContactPoint {
    Eigen::Vector3<T> witness_a;
    Eigen::Vector3<T> witness_b;
    T distance;
    Option<Feature> feature_a;
    Option<Feature> feature_b;
};

/// \brief Up to `max_points` points of contact sharing one normal, from B toward A: a sphere touches at one point, a
/// box resting on a face at its four corners.
template <typename T> struct ContactManifold {
    static constexpr usize max_points = 4;

    T deepest() const {
        T depth = points.front().distance;
        for (const ContactPoint<T> &point : points) {
            depth = std::min(depth, point.distance);
        }
        return depth;
    }
    /// \brief the same contact as B against A
    ContactManifold flipped() const {
        ContactManifold result{-normal, {}};
        for (const ContactPoint<T> &point : points) {
            result.points.push_back(
                {point.witness_b, point.witness_a, point.distance, point.feature_b, point.feature_a});
        }
        return result;
    }

    Eigen::Vector3<T> normal;
    std::vector<ContactPoint<T>> points;
};

using ContactPointf = ContactPoint<float>;
using ContactPointd = ContactPoint<double>;
using ContactManifoldf = ContactManifold<float>;
using ContactManifoldd = ContactManifold<double>;

} // namespace vernon::geometry

#endif

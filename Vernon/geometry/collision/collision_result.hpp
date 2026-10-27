#ifndef VERNON_GEOMETRY_COLLISION_COLLISION_RESULT_HPP
#define VERNON_GEOMETRY_COLLISION_COLLISION_RESULT_HPP

#include "geometry/common/common.hpp"

namespace vernon::geometry {

/// \brief Shape A against shape B. `distance` is the gap when apart and minus the penetration depth when overlapping;
/// `normal` is the unit direction A moves to separate, from B toward A. The witnesses are the closest points when
/// apart and the deepest points when overlapping, so witness_b = witness_a - distance * normal. A feature is the
/// polytope vertex, edge or face its witness lies on, none for a smooth shape: the pair of kinds tells a vertex-face
/// contact from an edge-edge one.
template <typename T, int DIM> struct CollisionResult {
    bool collision() const { return distance <= 0; }
    T penetration() const { return distance < 0 ? -distance : 0; }
    /// \brief the same contact as B against A
    CollisionResult flipped() const { return {witness_b, witness_a, -normal, distance, feature_b, feature_a}; }

    Eigen::Vector<T, DIM> witness_a;
    Eigen::Vector<T, DIM> witness_b;
    Eigen::Vector<T, DIM> normal;
    T distance;
    Option<Feature> feature_a;
    Option<Feature> feature_b;
};

template <typename T> using CollisionResult3 = CollisionResult<T, 3>;
template <typename T> using CollisionResult2 = CollisionResult<T, 2>;

using CollisionResult3f = CollisionResult3<float>;
using CollisionResult3d = CollisionResult3<double>;
using CollisionResult2f = CollisionResult2<float>;
using CollisionResult2d = CollisionResult2<double>;

} // namespace vernon::geometry

#endif

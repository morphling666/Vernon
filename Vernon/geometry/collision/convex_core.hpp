#ifndef VERNON_GEOMETRY_COLLISION_CONVEX_CORE_HPP
#define VERNON_GEOMETRY_COLLISION_CONVEX_CORE_HPP

#include "geometry/collision/collision_result.hpp"
#include "geometry/common/box.hpp"
#include "geometry/common/capsule.hpp"
#include "geometry/common/convex_hull.hpp"
#include "geometry/common/cylinder.hpp"
#include "geometry/common/mesh_triangle.hpp"
#include "geometry/common/sphere.hpp"
#include "utils/typed_transform.hpp"

#include <type_traits>

namespace vernon::geometry {

/// \brief Shape B's local frame as seen from shape A's: a narrow phase runs in A's frame, in double, so only the
/// offset between the shapes, never their distance from the world origin, meets the shapes' own precision.
template <int DIM> struct RelativePose {
    using Vector = Eigen::Vector<double, DIM>;
    using Matrix = Eigen::Matrix<double, DIM, DIM>;

    static RelativePose identity() { return {Matrix::Identity(), Vector::Zero()}; }
    template <typename P>
    static RelativePose between(const utils::RigidTransform<P, DIM> &world_from_a,
                                const utils::RigidTransform<P, DIM> &world_from_b) {
        const Matrix a_axes = world_from_a.linear().template cast<double>();
        const Vector offset =
            (world_from_b.translation().template cast<double>() - world_from_a.translation().template cast<double>());
        return {a_axes.transpose() * world_from_b.linear().template cast<double>(), a_axes.transpose() * offset};
    }

    RelativePose inverse() const { return {rotation.transpose(), -(rotation.transpose() * translation)}; }
    Vector point(const Vector &local) const { return (rotation * local) + translation; }
    Vector vector(const Vector &local) const { return rotation * local; }

    Matrix rotation;
    Vector translation;
};

/// \brief a sphere's center, which the sphere grows from by its radius
template <typename T, int DIM> struct PointCore {
    SupportPoint<T, DIM> support(const Eigen::Vector<T, DIM> &) const { return {Eigen::Vector<T, DIM>::Zero(), none}; }
    Option<Feature> feature(const std::array<u32, DIM> &, usize) const { return none; }
    template <int D = DIM, std::enable_if_t<D == 3, int> = 0>
    SupportingFace<T> supportingFace(const Eigen::Vector3<T> &) const {
        SupportingFace<T> face;
        face.add(Eigen::Vector3<T>::Zero());
        return face;
    }
};

/// \brief a capsule's axis, which the capsule grows from by its radius
template <typename T, int DIM> struct SegmentCore {
    SupportPoint<T, DIM> support(const Eigen::Vector<T, DIM> &dir) const {
        return {dir.dot(end - start) > 0 ? end : start, none};
    }
    Option<Feature> feature(const std::array<u32, DIM> &, usize) const { return none; }
    /// \brief the whole axis when it lies across `dir`, its end farther along `dir` otherwise
    template <int D = DIM, std::enable_if_t<D == 3, int> = 0>
    SupportingFace<T> supportingFace(const Eigen::Vector3<T> &dir) const {
        constexpr T across_cosine = static_cast<T>(0.1);
        const Eigen::Vector3<T> axis = end - start;
        SupportingFace<T> face;
        if (std::abs(axis.dot(dir)) <= across_cosine * axis.norm() * dir.norm()) {
            face.add(start);
            face.add(end);
        } else {
            face.add(support(dir).pos);
        }
        return face;
    }
    Eigen::Vector<T, DIM> start;
    Eigen::Vector<T, DIM> end;
};

/// \brief A convex shape as GJK sees it: a core grown by a margin. `smooth` marks the shapes whose pairs have closed
/// forms, so GJK only meets pairs with a polytope or a cylinder.
template <typename Shape> struct ConvexCore {
    static constexpr bool convex = false;
};

template <typename T, int DIM> struct ConvexCore<Sphere<T, DIM>> {
    using Scalar = T;
    static constexpr int dim = DIM;
    static constexpr bool convex = true;
    static constexpr bool smooth = true;
    static PointCore<T, DIM> core(const Sphere<T, DIM> &) { return {}; }
    static T margin(const Sphere<T, DIM> &sphere) { return sphere.radius(); }
};

template <typename T, int DIM> struct ConvexCore<Capsule<T, DIM>> {
    using Scalar = T;
    static constexpr int dim = DIM;
    static constexpr bool convex = true;
    static constexpr bool smooth = true;
    static SegmentCore<T, DIM> core(const Capsule<T, DIM> &capsule) {
        return {capsule.startPoint(), capsule.endPoint()};
    }
    static T margin(const Capsule<T, DIM> &capsule) { return capsule.radius(); }
};

/// \brief a shape that is its own core
template <typename T, int DIM, typename Shape> struct BareCore {
    using Scalar = T;
    static constexpr int dim = DIM;
    static constexpr bool convex = true;
    static constexpr bool smooth = false;
    static const Shape &core(const Shape &shape) { return shape; }
    static T margin(const Shape &) { return 0; }
};

template <typename T, int DIM> struct ConvexCore<Box<T, DIM>> : BareCore<T, DIM, Box<T, DIM>> {};
template <typename T> struct ConvexCore<ConvexHull<T>> : BareCore<T, 3, ConvexHull<T>> {};
template <typename T> struct ConvexCore<Cylinder<T>> : BareCore<T, 3, Cylinder<T>> {};
template <typename T> struct ConvexCore<MeshTriangle<T>> : BareCore<T, 3, MeshTriangle<T>> {};

template <typename Shape> inline constexpr bool is_convex_shape = ConvexCore<Shape>::convex;

/// \brief a core of scalar T in A's frame, through which GJK sees it in double
template <typename T, int DIM, typename Core> struct Posed {
    using Vector = Eigen::Vector<double, DIM>;

    SupportPoint<double, DIM> support(const Vector &dir) const {
        const SupportPoint<T, DIM> local = core.support((pose.rotation.transpose() * dir).template cast<T>());
        return {pose.point(local.pos.template cast<double>()), local.vertex};
    }
    Option<Feature> feature(const std::array<u32, DIM> &vertices, usize count) const {
        return core.feature(vertices, count);
    }
    template <int D = DIM, std::enable_if_t<D == 3, int> = 0>
    SupportingFace<double> supportingFace(const Vector &dir) const {
        const SupportingFace<T> local = core.supportingFace((pose.rotation.transpose() * dir).template cast<T>());
        SupportingFace<double> face;
        for (usize i = 0; i < local.vertices.size(); ++i) {
            face.add(pose.point(local.vertices[i].template cast<double>()), local.vertex_features[i],
                     local.edge_features[i]);
        }
        face.feature = local.feature;
        return face;
    }

    const Core &core;
    RelativePose<DIM> pose;
};

template <typename T, int DIM, typename Core>
Posed<T, DIM, Core> posed(const Core &core, const RelativePose<DIM> &pose) {
    return Posed<T, DIM, Core>{core, pose};
}

/// \brief B against A found in B's frame, as A against B in A's frame
template <int DIM>
CollisionResult<double, DIM> swapped(const CollisionResult<double, DIM> &b_against_a, const RelativePose<DIM> &b_in_a) {
    CollisionResult<double, DIM> result = b_against_a.flipped();
    result.witness_a = b_in_a.point(result.witness_a);
    result.witness_b = b_in_a.point(result.witness_b);
    result.normal = b_in_a.vector(result.normal);
    return result;
}

/// \brief a result found in A's frame, in the world through A's pose
template <typename P, int DIM>
CollisionResult<P, DIM> toWorld(const CollisionResult<double, DIM> &local,
                                const utils::RigidTransform<P, DIM> &pose_a) {
    const Eigen::Matrix<double, DIM, DIM> axes = pose_a.linear().template cast<double>();
    const Eigen::Vector<double, DIM> origin = pose_a.translation().template cast<double>();
    CollisionResult<P, DIM> result;
    result.witness_a = ((axes * local.witness_a) + origin).template cast<P>();
    result.witness_b = ((axes * local.witness_b) + origin).template cast<P>();
    result.normal = (axes * local.normal).template cast<P>();
    result.distance = static_cast<P>(local.distance);
    result.feature_a = local.feature_a;
    result.feature_b = local.feature_b;
    return result;
}

} // namespace vernon::geometry

#endif

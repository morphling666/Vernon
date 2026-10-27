#ifndef VERNON_BOX_H
#define VERNON_BOX_H

#include "bound.hpp"

namespace vernon {
namespace geometry {

/// \brief A box centered on its local origin along its local axes; a pose places it.
template <typename T, int DIM> class Box {
public:
    explicit Box(Eigen::Vector<T, DIM> size) : size_(std::move(size)) {}
    // e = n * 2 ^(n-1)
    constexpr size_t edgeNum() const { return DIM * (1 << (DIM - 1)); }
    // S_n = 2 * l1 * l2 * ... * ln * (1/l1 + 1/l2 + ... + 1/ln)
    T surfaceArea() const {
        T area = 0;
        for (int i = 0; i < DIM; ++i) {
            area += size_.prod() / size_(i);
        }
        return 2 * area;
    }
    // V_n = l1 * l2 * ... * ln
    T volume() const { return size_.prod(); }
    bool contain(const Eigen::Vector<T, DIM> &point, T tolerance = utils::epsilon<T>()) const {
        return (point.cwiseAbs().array() <= (halfExtent().array() + tolerance)).all();
    }
    /// \brief the surface point nearest `point` and the outward normal there
    ClosestPoint<T, DIM> closestPointOnSurface(const Eigen::Vector<T, DIM> &point) const {
        const Eigen::Vector<T, DIM> half = halfExtent();
        if (!contain(point, 0)) {
            const Eigen::Vector<T, DIM> clamped = point.cwiseMax(-half).cwiseMin(half);
            return ClosestPoint<T, DIM>{clamped, (point - clamped).normalized()};
        }
        int axis = 0;
        for (int i = 1; i < DIM; ++i) {
            if (half(i) - std::abs(point(i)) < half(axis) - std::abs(point(axis))) {
                axis = i;
            }
        }
        const T side = point(axis) >= 0 ? T(1) : T(-1);
        Eigen::Vector<T, DIM> projected = point;
        projected(axis) = side * half(axis);
        return ClosestPoint<T, DIM>{projected, side * Eigen::Vector<T, DIM>::Unit(axis)};
    }
    /// \brief an outside point's nearest surface point and normal; an inside point is its own, with a zero direction
    ClosestPoint<T, DIM> closestPointInVolume(const Eigen::Vector<T, DIM> &point) const {
        const Eigen::Vector<T, DIM> clamped = point.cwiseMax(-halfExtent()).cwiseMin(halfExtent());
        const Eigen::Vector<T, DIM> outside = point - clamped;
        if (outside.norm() < utils::epsilon<T>()) {
            return ClosestPoint<T, DIM>{point, Eigen::Vector<T, DIM>::Zero()};
        }
        return ClosestPoint<T, DIM>{clamped, outside.normalized()};
    }
    /// \brief Corner c lies at +half size on axis i when bit i of c is set, at -half size otherwise.
    Eigen::Vector<T, DIM> corner(u32 c) const {
        Eigen::Vector<T, DIM> local;
        for (int i = 0; i < DIM; ++i) {
            local(i) = ((c >> i) & 1U) ? size_(i) / 2 : -size_(i) / 2;
        }
        return local;
    }
    SupportPoint<T, DIM> support(const Eigen::Vector<T, DIM> &dir) const {
        u32 c = 0;
        for (int i = 0; i < DIM; ++i) {
            c |= dir(i) >= 0 ? (1U << i) : 0U;
        }
        return SupportPoint<T, DIM>{corner(c), c};
    }
    /// \brief The smallest feature holding every given corner, numbered over the corner bits: an edge runs along one
    /// axis a with the other bits fixed and is numbered a * 2^(DIM-1) plus those bits packed in axis order; a face of
    /// a 3D box fixes one axis a to side s (its bit) and is numbered 2a + s. None when the corners span the interior.
    Option<Feature> feature(const std::array<u32, DIM> &corners, usize count) const {
        constexpr u32 all = (1U << DIM) - 1;
        u32 agree = all;
        for (usize i = 1; i < count; ++i) {
            agree &= ~(corners[i] ^ corners[0]);
        }
        int free_count = 0;
        int free_axis = 0;
        int fixed_axis = 0;
        for (int i = 0; i < DIM; ++i) {
            if ((agree >> i) & 1U) {
                fixed_axis = i;
            } else {
                free_axis = i;
                ++free_count;
            }
        }
        if (free_count == 0) {
            return Feature{FeatureKind::Vertex, corners[0]};
        }
        if (free_count == 1) {
            const u32 low = corners[0] & ((1U << free_axis) - 1);
            const u32 high = (corners[0] >> (free_axis + 1)) << free_axis;
            return Feature{FeatureKind::Edge, (static_cast<u32>(free_axis) << (DIM - 1)) | low | high};
        }
        if (DIM == 3 && free_count == 2) {
            return Feature{FeatureKind::Face, (static_cast<u32>(fixed_axis) * 2) + ((corners[0] >> fixed_axis) & 1U)};
        }
        return none;
    }
    /// \brief the face whose outward normal is the axis nearest `dir`, its corners ccw seen from outside
    template <int D = DIM, std::enable_if_t<D == 3, int> = 0>
    SupportingFace<T> supportingFace(const Eigen::Vector3<T> &dir) const {
        int axis = 0;
        for (int i = 1; i < 3; ++i) {
            if (std::abs(dir(i)) > std::abs(dir(axis))) {
                axis = i;
            }
        }
        const u32 side = dir(axis) >= 0 ? 1U : 0U;
        const u32 u = 1U << ((axis + 1) % 3);
        const u32 v = 1U << ((axis + 2) % 3);
        const u32 fixed = side << axis;
        // e_u x e_v = e_axis, so this order is ccw about +axis; the far side runs it backwards
        std::array<u32, 4> corners{fixed, fixed | u, fixed | u | v, fixed | v};
        if (side == 0U) {
            std::swap(corners[1], corners[3]);
        }
        SupportingFace<T> face;
        for (usize i = 0; i < 4; ++i) {
            face.add(corner(corners[i]), Feature{FeatureKind::Vertex, corners[i]},
                     feature({corners[i], corners[(i + 1) % 4], 0}, 2));
        }
        face.feature = Feature{FeatureKind::Face, (static_cast<u32>(axis) * 2) + side};
        return face;
    }
    AxisAlignedBound<T, DIM> aabb() const { return AxisAlignedBound<T, DIM>(-halfExtent(), halfExtent()); }
    SphereBound<T, DIM> sphereBound() const {
        return SphereBound<T, DIM>(size_.norm() / 2, Eigen::Vector<T, DIM>::Zero());
    }
    // width, height, depth, ...
    const Eigen::Vector<T, DIM> &size() const { return size_; }
    Eigen::Vector<T, DIM> halfExtent() const { return size_ / 2; }

private:
    Eigen::Vector<T, DIM> size_;
};

template <typename T> using Box2 = Box<T, 2>;
template <typename T> using Box3 = Box<T, 3>;
using Box2f = Box2<float>;
using Box2d = Box2<double>;
using Box3f = Box3<float>;
using Box3d = Box3<double>;

} // namespace geometry
} // namespace vernon
#endif

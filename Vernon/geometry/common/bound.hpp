#ifndef VERNON_BOUND_H
#define VERNON_BOUND_H

#include "common.hpp"

#include <Eigen/Eigen>
#include <array>
#include <limits>
#include <type_traits>

namespace vernon {
namespace geometry {

template <typename T, int DIM> class SphereBound;

/// \brief Axis-aligned box stored as its two extreme corners. The default bound is empty: `valid()` is false, it
/// contains nothing, and a union with it yields the other operand.
template <typename T, int DIM> class AxisAlignedBound {
public:
    using Vector = Eigen::Vector<T, DIM>;

    AxisAlignedBound()
        : min_vertex_(Vector::Constant(std::numeric_limits<T>::max())),
          max_vertex_(Vector::Constant(std::numeric_limits<T>::lowest())) {}
    AxisAlignedBound(Vector min_v, Vector max_v) : min_vertex_(std::move(min_v)), max_vertex_(std::move(max_v)) {}
    template <typename Iterator, typename ValueFunc>
    AxisAlignedBound(Iterator begin, Iterator end, ValueFunc func) : AxisAlignedBound() {
        buildBound(begin, end, func);
    }
    // Corner expressions such as `min + offset` convert to Vector and take the corner constructor instead.
    template <typename Iterator, typename = std::enable_if_t<!std::is_convertible_v<Iterator, Vector>>>
    AxisAlignedBound(Iterator begin, Iterator end) : AxisAlignedBound() {
        buildBound(begin, end);
    }
    static AxisAlignedBound fromCenter(const Vector &center, const Vector &half_extent) {
        return AxisAlignedBound(center - half_extent, center + half_extent);
    }

    template <typename Iterator> void buildBound(Iterator begin, Iterator end) {
        buildBound(begin, end, [](Iterator it) -> Vector { return *it; });
    }
    template <typename Iterator, typename ValueFunc> void buildBound(Iterator begin, Iterator end, ValueFunc func) {
        *this = AxisAlignedBound();
        for (Iterator it = begin; it != end; ++it) {
            Union(Vector(func(it)));
        }
    }
    void buildBound(Vector min_v, Vector max_v) {
        min_vertex_ = std::move(min_v);
        max_vertex_ = std::move(max_v);
    }

    bool valid() const { return (min_vertex_.array() <= max_vertex_.array()).all(); }
    Vector center() const { return (min_vertex_ + max_vertex_) / 2; }
    Vector sizes() const { return max_vertex_ - min_vertex_; }
    Vector halfExtent() const { return sizes() / 2; }
    T length(int dim) const { return max_vertex_(dim) - min_vertex_(dim); }
    /// \brief the measure of the boundary (the perimeter in 2D), 0 for an empty bound
    T surfaceArea() const {
        const Vector extent = sizes().cwiseMax(T(0));
        T area = 0;
        for (int i = 0; i < DIM; ++i) {
            T face = 1;
            for (int j = 0; j < DIM; ++j) {
                face *= j == i ? T(1) : extent(j);
            }
            area += face;
        }
        return 2 * area;
    }
    int longestDim() const {
        int index = 0;
        sizes().maxCoeff(&index);
        return index;
    }

    void Union(const AxisAlignedBound &aabb) {
        if (!aabb.valid()) {
            return;
        }
        min_vertex_ = min_vertex_.cwiseMin(aabb.min_vertex_);
        max_vertex_ = max_vertex_.cwiseMax(aabb.max_vertex_);
    }
    void Union(const Vector &point) {
        min_vertex_ = min_vertex_.cwiseMin(point);
        max_vertex_ = max_vertex_.cwiseMax(point);
    }

    /// \brief normalize a point relative to aabb, min_v will be 0-vector, max_v will be 1-vector
    Vector normalization(const Vector &point) const {
        // the epsilon keeps a flat dimension from dividing by zero
        return (point - min_vertex_).cwiseQuotient(sizes() + Vector::Constant(static_cast<T>(1e-8)));
    }
    bool inBound(const Vector &point, T tolerance = utils::epsilon<T>()) const {
        return ((point - min_vertex_).array() >= -tolerance).all() &&
               ((max_vertex_ - point).array() >= -tolerance).all();
    }
    bool contains(const AxisAlignedBound &aabb) const {
        return (min_vertex_.array() <= aabb.min_vertex_.array()).all() &&
               (aabb.max_vertex_.array() <= max_vertex_.array()).all();
    }
    /// \brief the point of the bound nearest `point`, which is `point` itself inside; the direction runs from `point`
    /// to it, zero inside
    ClosestPoint<T, DIM> closestPointInVolume(const Vector &point) const {
        Vector closest = point.cwiseMax(min_vertex_).cwiseMin(max_vertex_);
        Vector delta = closest - point;
        if (delta.norm() < utils::epsilon<T>()) {
            return ClosestPoint<T, DIM>{closest, Vector::Zero()};
        }
        return ClosestPoint<T, DIM>{closest, delta.normalized()};
    }
    /// \brief corner i takes the max coordinate on the dimensions whose bit is set in i
    std::array<Vector, 1 << DIM> getCorners() const {
        std::array<Vector, 1 << DIM> corners;
        for (int i = 0; i < (1 << DIM); ++i) {
            for (int dim = 0; dim < DIM; ++dim) {
                corners[i](dim) = ((i >> dim) & 1) ? max_vertex_(dim) : min_vertex_(dim);
            }
        }
        return corners;
    }
    AxisAlignedBound getTransformed(const Eigen::Matrix<T, DIM + 1, DIM + 1> &transform) const {
        AxisAlignedBound result;
        for (const Vector &corner : getCorners()) {
            result.Union(Vector(transform.template topLeftCorner<DIM, DIM>() * corner +
                                transform.template topRightCorner<DIM, 1>()));
        }
        return result;
    }
    /// \brief Ray-AABB intersection via slab method; robust for any ray direction and box.
    RayIntersection<T> rayIntersection(const Ray<T, DIM> &ray) const {
        const T eps = static_cast<T>(1e-9);
        T t_min = std::numeric_limits<T>::lowest();
        T t_max = std::numeric_limits<T>::max();
        const auto &pos = ray.position();
        const auto &dir = ray.direction();

        if (inBound(pos)) {
            return RayIntersection<T>{true, 0};
        }

        for (int i = 0; i < DIM; ++i) {
            T d = dir(i);
            T o = pos(i);
            if (std::abs(d) < eps) {
                if (o < min_vertex_(i) || o > max_vertex_(i))
                    return RayIntersection<T>{false, 0};
                continue;
            }
            T t0 = (min_vertex_(i) - o) / d;
            T t1 = (max_vertex_(i) - o) / d;
            if (t0 > t1) {
                std::swap(t0, t1);
            }
            t_min = t_min > t0 ? t_min : t0;
            t_max = t_max < t1 ? t_max : t1;
            if (t_min > t_max) {
                return RayIntersection<T>{false, 0};
            }
        }
        T hit_t = t_min >= 0 ? t_min : t_max;
        return RayIntersection<T>{hit_t >= 0, hit_t >= 0 ? hit_t : 0};
    }
    bool boundIntersection(const AxisAlignedBound &bound) const {
        return (min_vertex_.array() <= bound.max_vertex_.array()).all() &&
               (bound.min_vertex_.array() <= max_vertex_.array()).all();
    }
    bool boundIntersection(const SphereBound<T, DIM> &bound) const;

    template <typename DT> AxisAlignedBound<DT, DIM> cast() const {
        return AxisAlignedBound<DT, DIM>(min_vertex_.template cast<DT>().eval(),
                                         max_vertex_.template cast<DT>().eval());
    }
    bool operator==(const AxisAlignedBound &other) const {
        return min_vertex_ == other.min_vertex_ && max_vertex_ == other.max_vertex_;
    }
    bool operator!=(const AxisAlignedBound &other) const { return !(*this == other); }

    const Vector &minVertex() const { return min_vertex_; }
    const Vector &maxVertex() const { return max_vertex_; }

private:
    Vector min_vertex_;
    Vector max_vertex_;
};

/// \brief Ball stored as center and radius. The default bound is empty: a negative radius, `valid()` false.
template <typename T, int DIM> class SphereBound {
public:
    using Vector = Eigen::Vector<T, DIM>;

    SphereBound() : center_(Vector::Zero()), radius_(std::numeric_limits<T>::lowest()) {}
    SphereBound(T radius, Vector center = Vector::Zero()) : center_(std::move(center)), radius_(radius) {}
    template <typename Iterator> SphereBound(Iterator begin, Iterator end) : SphereBound() { buildBound(begin, end); }
    template <typename Iterator, typename ValueFunc>
    SphereBound(Iterator begin, Iterator end, ValueFunc func) : SphereBound() {
        buildBound(begin, end, func);
    }

    /// \brief the ball around the points' axis-aligned bound
    template <typename Iterator> void buildBound(Iterator begin, Iterator end) {
        buildBound(begin, end, [](Iterator it) -> Vector { return *it; });
    }
    template <typename Iterator, typename ValueFunc> void buildBound(Iterator begin, Iterator end, ValueFunc func) {
        AxisAlignedBound<T, DIM> aabb(begin, end, func);
        if (!aabb.valid()) {
            *this = SphereBound();
            return;
        }
        center_ = aabb.center();
        radius_ = aabb.sizes().norm() / 2;
    }

    bool valid() const { return !(radius_ < 0); }
    const Vector &center() const { return center_; }
    T radius() const { return radius_; }

    void Union(const SphereBound &sbb) {
        if (!sbb.valid())
            return;
        if (!valid()) {
            *this = sbb;
            return;
        }
        Vector dir = sbb.center_ - center_;
        T dist = dir.norm();
        if (dist + sbb.radius_ <= radius_) {
            return;
        }
        if (dist + radius_ <= sbb.radius_) {
            *this = sbb;
            return;
        }
        T old_radius = radius_;
        radius_ = (old_radius + sbb.radius_ + dist) / 2;
        center_ += (radius_ - old_radius) * dir.normalized();
    }
    void Union(const Vector &point) {
        if (!valid()) {
            center_ = point;
            radius_ = 0;
            return;
        }
        Vector dir = point - center_;
        T dist = dir.norm();
        if (dist > radius_) {
            radius_ = (radius_ + dist) / 2;
            center_ = point - radius_ * dir.normalized();
        }
    }
    bool inBound(const Vector &point, T tolerance = utils::epsilon<T>()) const {
        return (point - center_).norm() < (radius_ + tolerance);
    }
    /// \brief the point of the ball nearest `point`, which is `point` itself inside; the direction runs from the
    /// center outward, zero inside
    ClosestPoint<T, DIM> closestPointInVolume(const Vector &point) const {
        Vector dir = point - center_;
        if (dir.norm() < radius_ + utils::epsilon<T>()) {
            return ClosestPoint<T, DIM>{point, Vector::Zero()};
        }
        return ClosestPoint<T, DIM>{center_ + radius_ * dir.normalized(), dir.normalized()};
    }
    RayIntersection<T> rayIntersection(const Ray<T, DIM> &ray) const {
        if (inBound(ray.position())) {
            return RayIntersection<T>{true, 0};
        }
        Vector center_to_pos = center_ - ray.position();
        T projection_len = center_to_pos.dot(ray.direction());
        T dist_square = center_to_pos.squaredNorm() - projection_len * projection_len;
        if (dist_square < radius_ * radius_) {
            // Line hits sphere at t = projection_len ± sqrt(r^2 - dist_square). Use entry (smaller t).
            T t = projection_len - std::sqrt(radius_ * radius_ - dist_square);
            // t < 0 when the ray points away from the sphere: the line hits the sphere behind the origin,
            // so the ray (half-line t >= 0) does not hit. Only report hit when intersection is in front.
            if (t >= 0) {
                return RayIntersection<T>{true, t};
            }
        }
        return RayIntersection<T>{false, 0};
    }
    bool boundIntersection(const SphereBound &bound) const {
        return (center_ - bound.center_).squaredNorm() <= (radius_ + bound.radius_) * (radius_ + bound.radius_);
    }
    bool boundIntersection(const AxisAlignedBound<T, DIM> &bound) const { return bound.boundIntersection(*this); }
    template <typename DT> SphereBound<DT, DIM> cast() const {
        return SphereBound<DT, DIM>(static_cast<DT>(radius_), center_.template cast<DT>().eval());
    }

private:
    Vector center_;
    T radius_;
};

template <typename T, int DIM>
bool AxisAlignedBound<T, DIM>::boundIntersection(const SphereBound<T, DIM> &bound) const {
    Vector nearest = bound.center().cwiseMax(min_vertex_).cwiseMin(max_vertex_);
    return (nearest - bound.center()).squaredNorm() <= bound.radius() * bound.radius();
}

template <typename T> using AxisAlignedBound3 = AxisAlignedBound<T, 3>;
template <typename T> using AxisAlignedBound2 = AxisAlignedBound<T, 2>;
using AxisAlignedBound2f = AxisAlignedBound2<float>;
using AxisAlignedBound2d = AxisAlignedBound2<double>;

using AxisAlignedBound3f = AxisAlignedBound3<float>;
using AxisAlignedBound3d = AxisAlignedBound3<double>;

template <typename T> using SphereBound3 = SphereBound<T, 3>;
template <typename T> using SphereBound2 = SphereBound<T, 2>;
using SphereBound2f = SphereBound2<float>;
using SphereBound2d = SphereBound2<double>;

using SphereBound3f = SphereBound3<float>;
using SphereBound3d = SphereBound3<double>;

} // namespace geometry
} // namespace vernon

#endif

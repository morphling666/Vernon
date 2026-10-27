#ifndef VERNON_CAPSULE_H
#define VERNON_CAPSULE_H

#include "bound.hpp"

namespace vernon {
namespace geometry {

/// \brief The points within `radius` of a segment `length` long along the last local axis (z in 3D), centered on the
/// local origin; a pose places it.
template <typename T, int DIM> class Capsule {
public:
    Capsule(T length, T radius) : length_(length), radius_(radius) {}
    bool contain(const Eigen::Vector<T, DIM> &point, T tolerance = utils::epsilon<T>()) const {
        return (point - nearestOnAxis(point)).norm() < (radius_ + tolerance);
    }
    /// \brief the surface point nearest `point` and the outward normal there; a point on the axis leaves along x
    ClosestPoint<T, DIM> closestPointOnSurface(const Eigen::Vector<T, DIM> &point) const {
        const Eigen::Vector<T, DIM> on_axis = nearestOnAxis(point);
        const Eigen::Vector<T, DIM> offset = point - on_axis;
        const Eigen::Vector<T, DIM> direction = offset.isZero(utils::epsilon<T>())
                                                    ? Eigen::Vector<T, DIM>(Eigen::Vector<T, DIM>::UnitX())
                                                    : offset.normalized();
        return ClosestPoint<T, DIM>{on_axis + (radius_ * direction), direction};
    }
    /// \brief an outside point's nearest surface point and normal; an inside point is its own, with a zero direction
    ClosestPoint<T, DIM> closestPointInVolume(const Eigen::Vector<T, DIM> &point) const {
        const Eigen::Vector<T, DIM> on_axis = nearestOnAxis(point);
        const Eigen::Vector<T, DIM> offset = point - on_axis;
        if (offset.norm() < (radius_ + utils::epsilon<T>())) {
            return ClosestPoint<T, DIM>{point, Eigen::Vector<T, DIM>::Zero()};
        }
        return ClosestPoint<T, DIM>{on_axis + (radius_ * offset.normalized()), offset.normalized()};
    }
    /// \brief negative inside
    T signedDistance(const Eigen::Vector<T, DIM> &point) const {
        return (point - nearestOnAxis(point)).norm() - radius_;
    }
    T volume() const {
        if constexpr (DIM == 2) {
            return (static_cast<T>(EIGEN_PI) * radius_ * radius_) + (2 * radius_ * length_);
        } else {
            return static_cast<T>(EIGEN_PI) * radius_ * radius_ * (length_ + (radius_ * 4 / 3));
        }
    }
    AxisAlignedBound<T, DIM> aabb() const {
        Eigen::Vector<T, DIM> reach = Eigen::Vector<T, DIM>::Constant(radius_);
        reach(DIM - 1) += length_ / 2;
        return AxisAlignedBound<T, DIM>(-reach, reach);
    }
    SphereBound<T, DIM> sphereBound() const {
        return SphereBound<T, DIM>((length_ / 2) + radius_, Eigen::Vector<T, DIM>::Zero());
    }
    Eigen::Vector<T, DIM> startPoint() const { return -endPoint(); }
    Eigen::Vector<T, DIM> endPoint() const { return Eigen::Vector<T, DIM>::Unit(DIM - 1) * (length_ / 2); }
    LineSegment<T, DIM> middleLine() const { return LineSegment<T, DIM>(startPoint(), endPoint()); }
    T length() const { return length_; }
    T radius() const { return radius_; }

private:
    Eigen::Vector<T, DIM> nearestOnAxis(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> on_axis = Eigen::Vector<T, DIM>::Zero();
        on_axis(DIM - 1) = std::clamp(point(DIM - 1), -length_ / 2, length_ / 2);
        return on_axis;
    }

    T length_;
    T radius_;
};

template <typename T> using Capsule2 = Capsule<T, 2>;
template <typename T> using Capsule3 = Capsule<T, 3>;
using Capsule2f = Capsule2<float>;
using Capsule2d = Capsule2<double>;
using Capsule3f = Capsule3<float>;
using Capsule3d = Capsule3<double>;

} // namespace geometry
} // namespace vernon

#endif

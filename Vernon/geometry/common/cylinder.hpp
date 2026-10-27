#ifndef VERNON_CYLINDER_H
#define VERNON_CYLINDER_H

#include "bound.hpp"

namespace vernon {
namespace geometry {

/// \brief A solid cylinder `length` long along the local z axis with `radius`, centered on the local origin; a pose
/// places it.
template <typename T> class Cylinder {
public:
    /// \brief the cap's supporting face is a regular polygon of this many corners inscribed in it
    static constexpr int cap_corners = 8;

    Cylinder(T length, T radius) : length_(length), radius_(radius) {}

    bool contain(const Eigen::Vector3<T> &point, T tolerance = utils::epsilon<T>()) const {
        return signedDistance(point) < tolerance;
    }
    /// \brief negative inside
    T signedDistance(const Eigen::Vector3<T> &point) const {
        const Eigen::Vector2<T> outside(point.template head<2>().norm() - radius_, std::abs(point.z()) - (length_ / 2));
        return std::min(outside.maxCoeff(), T(0)) + outside.cwiseMax(T(0)).norm();
    }
    /// \brief the surface point nearest `point` and the outward normal there
    ClosestPoint<T, 3> closestPointOnSurface(const Eigen::Vector3<T> &point) const {
        const T half = length_ / 2;
        const T radial = point.template head<2>().norm();
        const Eigen::Vector2<T> across = radial > utils::epsilon<T>()
                                             ? Eigen::Vector2<T>(point.template head<2>() / radial)
                                             : Eigen::Vector2<T>(Eigen::Vector2<T>::UnitX());
        if (!contain(point, 0)) {
            const Eigen::Vector3<T> clamped(across.x() * std::min(radial, radius_),
                                            across.y() * std::min(radial, radius_), std::clamp(point.z(), -half, half));
            return ClosestPoint<T, 3>{clamped, (point - clamped).normalized()};
        }
        const T side = point.z() >= 0 ? T(1) : T(-1);
        if (radius_ - radial < half - std::abs(point.z())) {
            const Eigen::Vector3<T> normal(across.x(), across.y(), 0);
            return ClosestPoint<T, 3>{Eigen::Vector3<T>(across.x() * radius_, across.y() * radius_, point.z()), normal};
        }
        return ClosestPoint<T, 3>{Eigen::Vector3<T>(point.x(), point.y(), side * half), Eigen::Vector3<T>(0, 0, side)};
    }
    /// \brief an outside point's nearest surface point and normal; an inside point is its own, with a zero direction
    ClosestPoint<T, 3> closestPointInVolume(const Eigen::Vector3<T> &point) const {
        if (contain(point)) {
            return ClosestPoint<T, 3>{point, Eigen::Vector3<T>::Zero()};
        }
        return closestPointOnSurface(point);
    }
    SupportPoint<T, 3> support(const Eigen::Vector3<T> &dir) const {
        const T radial = dir.template head<2>().norm();
        Eigen::Vector3<T> point(0, 0, dir.z() >= 0 ? length_ / 2 : -length_ / 2);
        if (radial > 0) {
            point.template head<2>() = dir.template head<2>() * (radius_ / radial);
        }
        return SupportPoint<T, 3>{point, none};
    }
    /// \brief a curved surface names no features
    Option<Feature> feature(const std::array<u32, 3> &, usize) const { return none; }
    /// \brief Toward the axis, the cap as an inscribed polygon ccw seen from outside; across it, the side's line
    /// segment; otherwise the support point.
    SupportingFace<T> supportingFace(const Eigen::Vector3<T> &dir) const {
        constexpr T cap_cosine = static_cast<T>(0.995);
        constexpr T side_cosine = static_cast<T>(0.1);
        const T cosine = dir.z() / dir.norm();
        SupportingFace<T> face;
        if (std::abs(cosine) >= cap_cosine) {
            const T side = cosine > 0 ? T(1) : T(-1);
            for (int i = 0; i < cap_corners; ++i) {
                const T angle = side * 2 * static_cast<T>(EIGEN_PI) * static_cast<T>(i) / cap_corners;
                face.add(Eigen::Vector3<T>(radius_ * std::cos(angle), radius_ * std::sin(angle), side * length_ / 2));
            }
        } else if (std::abs(cosine) <= side_cosine) {
            const Eigen::Vector3<T> rim = support(Eigen::Vector3<T>(dir.x(), dir.y(), 0)).pos;
            face.add(Eigen::Vector3<T>(rim.x(), rim.y(), -length_ / 2));
            face.add(Eigen::Vector3<T>(rim.x(), rim.y(), length_ / 2));
        } else {
            face.add(support(dir).pos);
        }
        return face;
    }
    T volume() const { return static_cast<T>(EIGEN_PI) * radius_ * radius_ * length_; }
    AxisAlignedBound3<T> aabb() const {
        const Eigen::Vector3<T> reach(radius_, radius_, length_ / 2);
        return AxisAlignedBound3<T>(-reach, reach);
    }
    SphereBound3<T> sphereBound() const {
        return SphereBound3<T>(Eigen::Vector2<T>(radius_, length_ / 2).norm(), Eigen::Vector3<T>::Zero());
    }
    T length() const { return length_; }
    T radius() const { return radius_; }

private:
    T length_;
    T radius_;
};

using Cylinderf = Cylinder<float>;
using Cylinderd = Cylinder<double>;

} // namespace geometry
} // namespace vernon

#endif

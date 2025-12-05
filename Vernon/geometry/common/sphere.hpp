#ifndef VERNON_SPHERE_H
#define VERNON_SPHERE_H

#include "common.hpp"

namespace vernon {
namespace geometry {

template <typename T, int DIM> class Sphere {
public:
    Sphere(T radius, Eigen::Vector<T, DIM> center = Eigen::Vector<T, DIM>::Zero())
        : center_(std::move(center)), radius_(radius) {}
    // S_n = (2 * pi^(n/2) / gamma(n/2)) r ^(n-1)
    T surfaceArea() const { return (2 * std::pow(M_PI, DIM / 2) * std::pow(radius_, DIM - 1)) / std::tgamma(DIM / 2); }
    // V_n = (pi^(n/2) / gamma(n/2 + 1)) r ^n
    T volume() const { return std::pow(M_PI, DIM / 2) * std::pow(radius_, DIM) / std::tgamma(DIM / 2 + 1); }
    bool contain(const Eigen::Vector<T, DIM> &point, T tolerance = utils::epsilon<T>()) const {
        return (point - center_).norm() < (radius_ + tolerance);
    }
    /// \brief closest point on sphere relative to point
    ClosestPoint<T, DIM> closestPointOnSurface(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> q;
        Eigen::Vector<T, DIM> dir = point - center_;
        Eigen::Vector<T, DIM> dir_norm = dir.normalized();
        T epi = utils::epsilon<T>();
        if (dir.isZero(epi)) {
            // collide with center, select any direction
            dir_norm.setZero();
            dir_norm(0) = 1;
        }
        return ClosestPoint<T, DIM>{center_ + radius_ * dir_norm, dir_norm};
    }
    /// \brief closest point on(in) sphere relative to point, external point will be clamp to sphere surface,
    /// internal point's closest point is itself
    ClosestPoint<T, DIM> closestPointInVolume(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> q;
        Eigen::Vector<T, DIM> dir = point - center_;
        T epi = utils::epsilon<T>();
        if (dir.isZero(epi) || dir.norm() < (radius_ + epi)) {
            // internal point
            return ClosestPoint<T, DIM>{point, Eigen::Vector<T, DIM>::Zero()};
        }
        return ClosestPoint<T, DIM>{center_ + radius_ * dir.normalized(), dir.normalized()};
    }
    /// \brief point to center distance, less than radius is internal sphere, larger than radius is extenal sphere
    T signedDistance(const Eigen::Vector<T, DIM> &point) const { return (point - center_).norm() - radius_; }
    /// \brief hx(dir) = max {x.dot(dir), x \in X}
    SupportVertex<DIM> getSupportVertex(const Eigen::Vector<T, DIM> &dir) const {
        Eigen::Vector<T, DIM> pos = center_ + (dir.normalized() * radius_);
        return SupportVertex<DIM>{pos.dot(dir), pos.template cast<double>()};
    }
    T radius() const { return radius_; }
    const Eigen::Vector<T, DIM> &center() const { return center_; }

protected:
    Eigen::Vector<T, DIM> center_;
    T radius_;
};

template <typename T> using Sphere2 = Sphere<T, 2>;
template <typename T> using Sphere3 = Sphere<T, 3>;
using Sphere2f = Sphere2<float>;
using Sphere2d = Sphere2<double>;
using Sphere3f = Sphere3<float>;
using Sphere3d = Sphere3<double>;

} // namespace geometry
} // namespace vernon

#endif
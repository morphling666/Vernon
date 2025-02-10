#ifndef VERNON_SPHERE_H
#define VERNON_SPHERE_H

#include "common.hpp"

namespace Vernon {
namespace Geometry {

template <typename T, int DIM> class Sphere {
public:
    Sphere(T radius, Eigen::Vector<T, DIM> center = Eigen::Vector<T, DIM>::Zero())
        : _center(std::move(center)), _radius(radius) {}
    // S_n = (2 * pi^(n/2) / gamma(n/2)) r ^(n-1)
    T surfaceArea() const { return (2 * std::pow(M_PI, DIM / 2) * std::pow(_radius, DIM - 1)) / std::tgamma(DIM / 2); }
    // V_n = (pi^(n/2) / gamma(n/2 + 1)) r ^n
    T volume() const { return std::pow(M_PI, DIM / 2) * std::pow(_radius, DIM) / std::tgamma(DIM / 2 + 1); }
    bool contain(const Eigen::Vector<T, DIM> &point, T tolerance = Utils::epsilon<T>()) const {
        return (point - _center).norm() < (_radius + tolerance);
    }
    /// \brief closest point on sphere relative to point
    ClosestPoint<T, DIM> closestPointOnSurface(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> q;
        Eigen::Vector<T, DIM> dir = point - _center;
        Eigen::Vector<T, DIM> dir_norm = dir.normalized();
        T epi = Utils::epsilon<T>();
        if (dir.isZero(epi)) {
            // collide with center, select any direction
            dir_norm.setZero();
            dir_norm(0) = 1;
        }
        return ClosestPoint<T, DIM>{_center + _radius * dir_norm, dir_norm};
    }
    /// \brief closest point on(in) sphere relative to point, external point will be clamp to sphere surface,
    /// internal point's closest point is itself
    ClosestPoint<T, DIM> closestPointInVolume(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> q;
        Eigen::Vector<T, DIM> dir = point - _center;
        T epi = Utils::epsilon<T>();
        if (dir.isZero(epi) || dir.norm() < (_radius + epi)) {
            // internal point
            return ClosestPoint<T, DIM>{point, Eigen::Vector<T, DIM>::Zero()};
        }
        return ClosestPoint<T, DIM>{_center + _radius * dir.normalized(), dir.normalized()};
    }
    /// \brief point to center distance, less than radius is internal sphere, larger than radius is extenal sphere
    T signedDistance(const Eigen::Vector<T, DIM> &point) const { return (point - _center).norm() - _radius; }

    T radius() const { return _radius; }
    const Eigen::Vector<T, DIM> &center() const { return _center; }

protected:
    Eigen::Vector<T, DIM> _center;
    T _radius;
};

template <typename T> using Sphere2 = Sphere<T, 2>;
template <typename T> using Sphere3 = Sphere<T, 3>;
using Sphere2f = Sphere2<float>;
using Sphere2d = Sphere2<double>;
using Sphere3f = Sphere3<float>;
using Sphere3d = Sphere3<double>;

} // namespace Geometry
} // namespace Vernon

#endif
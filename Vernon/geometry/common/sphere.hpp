#ifndef VERNON_SPHERE_H
#define VERNON_SPHERE_H

#include "common.hpp"

namespace vernon {
namespace geometry {

template <typename T, int DIM> class Sphere {
public:
    Sphere(T radius, Eigen::Vector<T, DIM> center = Eigen::Vector<T, DIM>::Zero())
        : center_(std::move(center)), radius_(radius) {}
    /// Surface area of n-sphere (boundary of n-ball). Gamma(z) generalizes factorial:
    /// Gamma(n)=(n-1)! for integer n; Gamma(1/2)=sqrt(pi); Gamma(z+1)=z*Gamma(z).
    /// 2D: n/2=1, Gamma(1)=1 -> S_2 = 2*pi*r (circle circumference).
    /// 3D: n/2=3/2, Gamma(3/2)=sqrt(pi)/2 -> S_3 = 4*pi*r^2.
    /// S_n = (2 * pi^(n/2) / Gamma(n/2)) * r^(n-1)
    T surfaceArea() const {
        const T n_half = static_cast<T>(DIM) / 2;
        return (2 * std::pow(static_cast<T>(M_PI), n_half) * std::pow(radius_, static_cast<T>(DIM - 1))) /
               std::tgamma(n_half);
    }
    /// Volume of n-ball. 2D: V_2 = pi*r^2 (disk). 3D: Gamma(5/2)=3*sqrt(pi)/4 -> V_3 = (4/3)*pi*r^3.
    /// V_n = (pi^(n/2) / Gamma(n/2 + 1)) * r^n
    T volume() const {
        const T n_half = static_cast<T>(DIM) / 2;
        return std::pow(static_cast<T>(M_PI), n_half) * std::pow(radius_, static_cast<T>(DIM)) /
               std::tgamma(n_half + 1);
    }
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
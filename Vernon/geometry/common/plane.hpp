#ifndef VERNON_PLANE_H
#define VERNON_PLANE_H

#include "bound.hpp"

namespace vernon::geometry {

/// \brief all points X on the plane satify n.dot(X) = d
template <typename T, int DIM> struct HyperPlane {
    /// \brief assume the closest point is q, we must have q = p - t * n with a t, insert q into the plane
    /// n.dot(p - t*n) = d, n.dot(p) - t * n.dot(n) = d
    /// t = (n.dot(p) - d) / n.dot(n)
    /// so q = p - t * n
    Eigen::Vector<T, DIM> closestPointOnPlane(const Eigen::Vector<T, DIM> &point) const {
        T t = (normal.dot(point) - distance) / normal.dot(normal);
        return point - t * normal;
    }
    /// \brief dist = p - q = t * n, dist.norm() = t * n.norm()
    T signedDistance(const Eigen::Vector<T, DIM> &point) const {
        return (normal.dot(point) - distance) / normal.norm();
    }
    friend std::ostream &operator<<(std::ostream &o, const HyperPlane &plane) {
        o << "normal=" << plane.normal << std::endl;
        o << "distance=" << plane.distance << std::endl;
        return o;
    }
    // might not be unit normal
    Eigen::Vector<T, DIM> normal;
    T distance;
};

template <typename T, int DIM> class PlaneSurface : public HyperPlane<T, DIM> {
public:
    PlaneSurface() : HyperPlane<T, DIM>{Eigen::Vector<T, DIM>::Zero(), 0} {}
    PlaneSurface(const Eigen::Vector<T, DIM> &point, const Eigen::Vector<T, DIM> &n) {
        HyperPlane<T, DIM>::normal = n.normalized();
        HyperPlane<T, DIM>::distance = HyperPlane<T, DIM>::normal.dot(point);
    }

    /// \brief Contain when the volume lies wholly on the negative side, Disjoint when wholly on the positive side.
    ShapeRelation checkRelation(const AxisAlignedBound<T, DIM> &box) const {
        const T reach = box.halfExtent().dot(HyperPlane<T, DIM>::normal.cwiseAbs());
        return relation(offset(box.center()), reach);
    }
    ShapeRelation checkRelation(const SphereBound<T, DIM> &sphere) const {
        return relation(offset(sphere.center()), sphere.radius() * HyperPlane<T, DIM>::normal.norm());
    }
    ShapeRelation checkRelation(const Eigen::Vector<T, DIM> &position) const { return relation(offset(position), 0); }

private:
    /// \brief the signed distance scaled by the normal's length
    T offset(const Eigen::Vector<T, DIM> &point) const {
        return HyperPlane<T, DIM>::normal.dot(point) - HyperPlane<T, DIM>::distance;
    }
    static ShapeRelation relation(T offset, T reach) {
        if (offset > reach) {
            return ShapeRelation::Disjoint;
        }
        return offset < -reach ? ShapeRelation::Contain : ShapeRelation::Intersect;
    }
};

template <typename T> using PlaneSurface3 = PlaneSurface<T, 3>;

using PlaneSurface3f = PlaneSurface3<float>;
using PlaneSurface3d = PlaneSurface3<double>;

} // namespace vernon::geometry

#endif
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

    ShapeRelation checkRelation(const AxisAlignedBound<T, DIM> &box) const {
        const Eigen::Vector<T, DIM> &center = box.center();
        // Calculate half-extents (distance from center to max vertex)
        Eigen::Vector<T, DIM> extents = box.maxVertex() - box.center();
        // Calculate projection radius: sum of extents projected onto plane normal
        // This gives the maximum distance from center to any box vertex along the normal
        T r = 0;
        for (int i = 0; i < DIM; ++i) {
            r += extents(i) * std::abs(HyperPlane<T, DIM>::normal(i));
        }

        T dist = HyperPlane<T, DIM>::signedDistance(center);
        // If |dist| <= r, the box intersects the plane
        if (std::abs(dist) <= r) {
            return ShapeRelation::Intersect;
        } else if (dist > r) {
            // If dist > r, box is entirely on positive side (Disjoint from plane's perspective)
            return ShapeRelation::Disjoint;
        }
        // If dist < -r, box is entirely on negative side (Contain - plane contains box on negative side)
        return ShapeRelation::Contain;
    }
    ShapeRelation checkRelation(const SphereBound<T, DIM> &sphere) const {
        const Eigen::Vector<T, DIM> &center = sphere.center();
        T radius = sphere.radius();
        T dist = HyperPlane<T, DIM>::signedDistance(center);
        // If |dist| <= r, the sphere intersects the plane
        if (std::abs(dist) <= radius) {
            return ShapeRelation::Intersect;
        } else if (dist > radius) {
            // If dist > r, sphere is entirely on positive side (Disjoint from plane's perspective)
            return ShapeRelation::Disjoint;
        }
        // If dist < -r, sphere is entirely on negative side (Contain - plane contains sphere on negative side)
        return ShapeRelation::Contain;
    }
    ShapeRelation checkRelation(const Eigen::Vector<T, DIM> &position) const {
        T dist = HyperPlane<T, DIM>::signedDistance(position);
        if (dist < 0) {
            return ShapeRelation::Contain;
        } else if (dist > 0) {
            return ShapeRelation::Disjoint;
        }
        return ShapeRelation::Intersect;
    }
};

template <typename T> using PlaneSurface3 = PlaneSurface<T, 3>;

using PlaneSurface3f = PlaneSurface3<float>;
using PlaneSurface3d = PlaneSurface3<double>;

} // namespace vernon::geometry

#endif
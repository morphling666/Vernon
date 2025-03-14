#ifndef VERNON_BOX_H
#define VERNON_BOX_H

#include "common.hpp"
#include <iostream>

namespace vernon {
namespace geometry {

template <typename T, int DIM> class Box {
public:
    Box(Eigen::Vector<T, DIM> size, Eigen::Vector<T, DIM> center = Eigen::Vector<T, DIM>::Zero(),
        Eigen::Matrix<T, DIM, DIM> orient = Eigen::Matrix<T, DIM, DIM>::Identity())
        : _center(std::move(center)), _size(std::move(size)), _orient(std::move(orient)) {}
    // e = n * 2 ^(n-1)
    constexpr size_t edgeNum() const { return DIM * (1 << (DIM - 1)); }
    // S_n = 2 * l1 * l2 * ... * ln * (1/l1 + 1/l2 + ... + 1/ln)
    T surfaceArea() const {
        T area = 1;
        for (int i = 0; i < DIM; ++i) {
            area += _size.prod() / _size(i);
        }
        return 2 * area;
    }
    bool contain(const Eigen::Vector<T, DIM> &point, T tolerance = utils::epsilon<T>()) const {
        Eigen::Vector<T, DIM> offset = point - _center;
        // R * coord + center = point
        Eigen::Vector<T, DIM> coord = _orient.transpose() * offset;
        for (int i = 0; i < DIM; ++i) {
            if (std::abs(coord(i)) > (_size(i) / 2 + tolerance))
                return false;
        }
        return true;
    }
    // V_n = l1 * l2 * ... * ln
    T volume() const { return _size.prod(); }
    ClosestPoint<T, DIM> closestPointOnSurface(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> offset = point - _center;
        // R * coord + center = point
        Eigen::Vector<T, DIM> coord = _orient.transpose() * offset;
        T epi = utils::epsilon<T>();
        if (offset.isZero(epi)) {
            // point is collide with center, select shortest direction
            T dist = _size(0);
            int idx = 0;
            for (int i = 1; i < DIM; ++i) {
                if (_size(i) > dist) {
                    idx = i;
                    dist = _size(i);
                }
            }
            return ClosestPoint<T, DIM>{_center + _orient.col(idx) * dist / 2, _orient.col(idx)};
        }
        Eigen::Vector<T, DIM> quatra;
        Eigen::Vector<T, DIM> multiplier;
        Eigen::Vector<T, DIM> dist;
        Eigen::Vector<T, DIM> half_extents = _size / 2;
        int idx = -1;
        T internal_min_dist = std::numeric_limits<T>::max();
        bool is_contain = true;
        for (int i = 0; i < DIM; ++i) {
            if (coord(i) > 0) {
                multiplier(i) = 1;
                quatra(i) = 1;
                dist(i) = coord(i) - half_extents(i);
            } else {
                multiplier(i) = -1;
                quatra(i) = -1;
                dist(i) = -coord(i) - half_extents(i);
            }
            if (dist(i) <= 0) {
                multiplier(i) = 0;
                if (std::abs(dist(i)) < internal_min_dist) {
                    idx = i;
                    internal_min_dist = std::abs(dist(i));
                }
            } else {
                is_contain = false;
            }
        }
        if (is_contain) {
            // internal point must project on one surface
            Eigen::Vector<T, DIM> direction = _orient.col(idx) * quatra(idx);
            return ClosestPoint<T, DIM>{point + direction * internal_min_dist, direction.normalized()};
        }
        // external point
        Eigen::Vector<T, DIM> direction = _orient * multiplier.cwiseProduct(half_extents);
        return ClosestPoint<T, DIM>{_center + direction, direction.normalized()};
    }
    /// \brief closest point on(in) box relative to point, external point will map to box surface,
    /// internal point's closest point is itself
    ClosestPoint<T, DIM> closestPointInVolume(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> d = point - _center;
        // Start result at center of box; make steps from there
        Eigen::Vector<T, DIM> q = _center;
        Eigen::Vector<T, DIM> half_extent = _size / 2;
        // For each OBB axis...
        for (int i = 0; i < DIM; i++) {
            // ...project d onto that axis to get the distance
            // along the axis of d from the box center
            T dist = d.dot(orient(i));
            // If distance farther than the box extents, clamp to the box
            if (dist > half_extent(i))
                dist = half_extent(i);
            if (dist < -half_extent(i))
                dist = -half_extent(i);
            // Step that distance along the axis to get world coordinate
            q += dist * orient(i);
        }
        return ClosestPoint<T, DIM>{q, (q - point).normalized()};
    }
    const auto orient(int i) const { return _orient.col(i); }
    const Eigen::Vector<T, DIM> &center() const { return _center; }
    const Eigen::Vector<T, DIM> &size() const { return _size; }
    const Eigen::Matrix<T, DIM, DIM> &orient() const { return _orient; }

protected:
    Eigen::Vector<T, DIM> _center;
    // width, height, depth, ...
    Eigen::Vector<T, DIM> _size;
    // R
    Eigen::Matrix<T, DIM, DIM> _orient;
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
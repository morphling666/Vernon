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
        : center_(std::move(center)), size_(std::move(size)), orient_(std::move(orient)) {}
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
    bool contain(const Eigen::Vector<T, DIM> &point, T tolerance = utils::epsilon<T>()) const {
        Eigen::Vector<T, DIM> offset = point - center_;
        // R * coord + center = point
        Eigen::Vector<T, DIM> coord = orient_.transpose() * offset;
        for (int i = 0; i < DIM; ++i) {
            if (std::abs(coord(i)) > (size_(i) / 2 + tolerance))
                return false;
        }
        return true;
    }
    // V_n = l1 * l2 * ... * ln
    T volume() const { return size_.prod(); }
    ClosestPoint<T, DIM> closestPointOnSurface(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> offset = point - center_;
        // R * coord + center = point
        Eigen::Vector<T, DIM> coord = orient_.transpose() * offset;
        T epi = utils::epsilon<T>();
        if (offset.isZero(epi)) {
            // point is at center, select shortest direction (closest face)
            T dist = size_(0);
            int idx = 0;
            for (int i = 1; i < DIM; ++i) {
                if (size_(i) < dist) {
                    idx = i;
                    dist = size_(i);
                }
            }
            return ClosestPoint<T, DIM>{center_ + orient_.col(idx) * dist / 2, orient_.col(idx)};
        }
        Eigen::Vector<T, DIM> quatra;
        Eigen::Vector<T, DIM> multiplier;
        Eigen::Vector<T, DIM> dist;
        Eigen::Vector<T, DIM> half_extents = size_ / 2;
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
            Eigen::Vector<T, DIM> direction = orient_.col(idx) * quatra(idx);
            return ClosestPoint<T, DIM>{point + direction * internal_min_dist, direction.normalized()};
        }
        // external point
        Eigen::Vector<T, DIM> direction = orient_ * multiplier.cwiseProduct(half_extents);
        return ClosestPoint<T, DIM>{center_ + direction, direction.normalized()};
    }
    /// \brief closest point on(in) box relative to point, external point will map to box surface,
    /// internal point's closest point is itself
    ClosestPoint<T, DIM> closestPointInVolume(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> d = point - center_;
        // Start result at center of box; make steps from there
        Eigen::Vector<T, DIM> q = center_;
        Eigen::Vector<T, DIM> half_extent = size_ / 2;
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
        Eigen::Vector<T, DIM> delta = q - point;
        T epi = utils::epsilon<T>();
        if (delta.norm() < epi) {
            return ClosestPoint<T, DIM>{q, Eigen::Vector<T, DIM>::Zero()};
        }
        return ClosestPoint<T, DIM>{q, delta.normalized()};
    }
    /// \brief hx(dir) = max {x.dot(dir), x \in X}
    SupportVertex<DIM> getSupportVertex(const Eigen::Vector<T, DIM> &dir) const {
        // half sizes
        Eigen::Vector<T, DIM> half = size_ * (T)0.5;

        // direction in local space
        Eigen::Matrix<T, DIM, DIM> R = orient_; // columns = local basis
        Eigen::Vector<T, DIM> d_local = R.transpose() * dir;

        // compute extreme vertex in local space
        Eigen::Vector<T, DIM> p_local;
        for (int i = 0; i < DIM; ++i)
            p_local[i] = (d_local[i] >= 0 ? half[i] : -half[i]);

        // convert back to world space
        Eigen::Vector<T, DIM> pos = center_ + R * p_local;
        return SupportVertex<DIM>{pos.dot(dir), pos.template cast<double>()};
    }
    const auto orient(int i) const { return orient_.col(i); }
    const Eigen::Vector<T, DIM> &center() const { return center_; }
    const Eigen::Vector<T, DIM> &size() const { return size_; }
    const Eigen::Matrix<T, DIM, DIM> &orient() const { return orient_; }

protected:
    Eigen::Vector<T, DIM> center_;
    // width, height, depth, ...
    Eigen::Vector<T, DIM> size_;
    // R
    Eigen::Matrix<T, DIM, DIM> orient_;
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
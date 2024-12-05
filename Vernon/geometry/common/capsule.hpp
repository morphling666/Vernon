#ifndef VERNON_CAPSULE_H
#define VERNON_CAPSULE_H

#include "common.hpp"

namespace Vernon {
namespace Geometry {

template <typename T, int DIM> class Capsule {
public:
    Capsule(T length, T radius)
        : middle_line(Eigen::Vector<T, DIM>::Zero(), Eigen::Vector<T, DIM>::Zero()), _radius(radius) {
        Eigen::Vector<T, DIM> start_point = middle_line.vertex(0);
        Eigen::Vector<T, DIM> end_point = middle_line.vertex(1);
        start_point(DIM - 1) -= length / 2;
        end_point(DIM - 1) += length / 2;
        middle_line = LineSegment<T, DIM>(std::move(start_point), std::move(end_point));
    }
    Capsule(Eigen::Vector<T, DIM> start_point, Eigen::Vector<T, DIM> end_point, T radius)
        : middle_line(std::move(start_point), std::move(end_point)), _radius(radius) {}
    bool contain(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> q = middle_line.closestPointOnSegment(point);
        T epi = 1e-8;
        if ((point - q).norm() < _radius + epi) {
            return true;
        }
        return false;
    }
    /// \brief closest point on sphere relative to point
    ClosestPoint<T, DIM> closestPointOnSurface(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> q = middle_line.closestPointOnSegment(point);
        Eigen::Vector<T, DIM> dir = point - q;
        Eigen::Vector<T, DIM> dir_norm = dir.normalized();
        T epi = 1e-8;
        if (dir.isZero(epi)) {
            // collide with center, select any direction
            dir_norm.setZero();
            dir_norm(0) = 1;
        }
        return ClosestPoint<T, DIM>{q + _radius * dir_norm, dir_norm};
    }
    /// \brief closest point on(in) sphere relative to point, external point will be clamp to sphere surface,
    /// internal point's closest point is itself
    ClosestPoint<T, DIM> closestPointInVolume(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> q = middle_line.closestPointOnSegment(point);
        Eigen::Vector<T, DIM> dir = point - q;
        Eigen::Vector<T, DIM> dir_norm = dir.normalized();
        T epi = 1e-8;
        if (dir.norm() < (_radius + epi)) {
            // in volume, closest point is itself
            return ClosestPoint<T, DIM>{point, Eigen::Vector<T, DIM>::Zero()};
        }
        return ClosestPoint<T, DIM>{q + _radius * dir_norm, dir_norm};
    }
    /// \brief external is positive, internal is negative
    T signedDistance(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> q = middle_line.closestPointOnSegment(point);
        return (point - q).norm() - _radius;
    }
    Eigen::Vector<T, DIM> direction() const { return middle_line.vertex(1) - middle_line.vertex(0); }
    Eigen::Vector<T, DIM> center() const { return (middle_line.vertex(0) + middle_line.vertex(1)) / 2; }
    const auto startPoint() const { return middle_line.vertex(0); }
    const auto endPoint() const { return middle_line.vertex(1); }
    const LineSegment<T, DIM> &middleLine() const { return middle_line; }
    T radius() const { return _radius; }
    auto startPoint() { return middle_line.vertex(0); }
    auto endPoint() { return middle_line.vertex(1); }
    LineSegment<T, DIM> &middleLine() { return middle_line; }
    T &radius() { return _radius; }

protected:
    // Medial line segment
    LineSegment<T, DIM> middle_line;
    T _radius;
};

template <typename T> using Capsule2 = Capsule<T, 2>;
template <typename T> using Capsule3 = Capsule<T, 3>;
using Capsule2f = Capsule2<float>;
using Capsule2d = Capsule2<double>;
using Capsule3f = Capsule3<float>;
using Capsule3d = Capsule3<double>;

} // namespace Geometry
} // namespace Vernon

#endif
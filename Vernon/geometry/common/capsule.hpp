#ifndef VERNON_CAPSULE_H
#define VERNON_CAPSULE_H

#include "common.hpp"

namespace vernon {
namespace geometry {

template <typename T, int DIM> class Capsule {
public:
    Capsule(T length, T radius)
        : middle_line_(Eigen::Vector<T, DIM>::Zero(), Eigen::Vector<T, DIM>::Zero()), radius_(radius) {
        Eigen::Vector<T, DIM> start_point = middle_line_.vertex(0);
        Eigen::Vector<T, DIM> end_point = middle_line_.vertex(1);
        start_point(DIM - 1) -= length / 2;
        end_point(DIM - 1) += length / 2;
        middle_line_ = LineSegment<T, DIM>(std::move(start_point), std::move(end_point));
    }
    Capsule(Eigen::Vector<T, DIM> start_point, Eigen::Vector<T, DIM> end_point, T radius)
        : middle_line_(std::move(start_point), std::move(end_point)), radius_(radius) {}
    bool contain(const Eigen::Vector<T, DIM> &point, T tolerance = utils::epsilon<T>()) const {
        Eigen::Vector<T, DIM> q = middle_line_.closestPointOnSegment(point);
        return (point - q).norm() < (radius_ + tolerance);
    }
    /// \brief closest point on sphere relative to point
    ClosestPoint<T, DIM> closestPointOnSurface(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> q = middle_line_.closestPointOnSegment(point);
        Eigen::Vector<T, DIM> dir = point - q;
        Eigen::Vector<T, DIM> dir_norm = dir.normalized();
        T epi = utils::epsilon<T>();
        if (dir.isZero(epi)) {
            // collide with center, select any direction
            dir_norm.setZero();
            dir_norm(0) = 1;
        }
        return ClosestPoint<T, DIM>{q + radius_ * dir_norm, dir_norm};
    }
    /// \brief closest point on(in) sphere relative to point, external point will be clamp to sphere surface,
    /// internal point's closest point is itself
    ClosestPoint<T, DIM> closestPointInVolume(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> q = middle_line_.closestPointOnSegment(point);
        Eigen::Vector<T, DIM> dir = point - q;
        Eigen::Vector<T, DIM> dir_norm = dir.normalized();
        T epi = utils::epsilon<T>();
        if (dir.norm() < (radius_ + epi)) {
            // in volume, closest point is itself
            return ClosestPoint<T, DIM>{point, Eigen::Vector<T, DIM>::Zero()};
        }
        return ClosestPoint<T, DIM>{q + radius_ * dir_norm, dir_norm};
    }
    /// \brief external is positive, internal is negative
    T signedDistance(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> q = middle_line_.closestPointOnSegment(point);
        return (point - q).norm() - radius_;
    }
    /// \brief hx(dir) = max {x.dot(dir), x \in X}
    SupportVertex<DIM> getSupportVertex(const Eigen::Vector<T, DIM> &dir) const {
        Eigen::Vector<T, DIM> dir_norm = dir.normalized();
        Eigen::Vector<T, DIM> C =
            (dir_norm.dot(middle_line_.vertex(1) - middle_line_.vertex(0)) > 0 ? middle_line_.vertex(1)
                                                                               : middle_line_.vertex(0));
        Eigen::Vector<T, DIM> pos = C + radius_ * dir_norm;
        return SupportVertex<DIM>{pos.dot(dir), pos.template cast<double>()};
    }
    Eigen::Vector<T, DIM> direction() const { return middle_line_.vertex(1) - middle_line_.vertex(0); }
    Eigen::Vector<T, DIM> center() const { return (middle_line_.vertex(0) + middle_line_.vertex(1)) / 2; }
    const auto startPoint() const { return middle_line_.vertex(0); }
    const auto endPoint() const { return middle_line_.vertex(1); }
    const LineSegment<T, DIM> &middleLine() const { return middle_line_; }
    T radius() const { return radius_; }
    auto startPoint() { return middle_line_.vertex(0); }
    auto endPoint() { return middle_line_.vertex(1); }
    LineSegment<T, DIM> &middleLine() { return middle_line_; }
    T &radius() { return radius_; }

protected:
    // Medial line segment
    LineSegment<T, DIM> middle_line_;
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
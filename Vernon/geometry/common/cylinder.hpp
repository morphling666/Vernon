#ifndef VERNON_CYLINDER_H
#define VERNON_CYLINDER_H

#include "common.hpp"

namespace vernon {
namespace geometry {

/// TODO: not fully functional ready
/// \brief only have 3d version
template <typename T> class Cylinder {
public:
    Cylinder(T length, T radius) : middle_line_(Eigen::Vector3<T>::Zero(), Eigen::Vector3<T>::Zero()), radius_(radius) {
        Eigen::Vector3<T> start_point = middle_line_.vertex(0);
        Eigen::Vector3<T> end_point = middle_line_.vertex(1);
        start_point(2) -= length / 2;
        end_point(2) += length / 2;
        middle_line_ = LineSegment<T, 3>(std::move(start_point), std::move(end_point));
    }
    Cylinder(Eigen::Vector3<T> start_point, Eigen::Vector3<T> end_point, T radius)
        : middle_line_(std::move(start_point), std::move(end_point)), radius_(radius) {}
    bool contain(const Eigen::Vector3<T> &point, T tolerance = utils::epsilon<T>()) const {
        Eigen::Vector3<T> q1 = middle_line_.closestPointOnSegment(point);
        Eigen::Vector3<T> q2 = middle_line_.toLine().closestPointOnLine(point);
        // should between top and bottom
        if ((q1 - q2).norm() < tolerance) {
            T dist = (point - q1).norm();
            // proj distance should less than radius
            if (dist < radius_ + tolerance) {
                return true;
            }
        }
        return false;
    }
    /// \brief closest point on cyliner relative to point
    ClosestPoint<T, 3> closestPointOnSurface(const Eigen::Vector3<T> &point) const {
        Eigen::Vector3<T> q1 = middle_line_.closestPointOnSegment(point);
        Eigen::Vector3<T> q2 = middle_line_.toLine().closestPointOnLine(point);
        T epi = utils::epsilon<T>();
        Eigen::Vector3<T> dir = point - q2;
        T dist = dir.norm();
        Eigen::Vector3<T> dir_norm = dir.normalized();
        // zero distance
        if (dist < epi) {
            // select one direction which orth to line
            Eigen::Vector3<T> ab = middle_line_.vertex(0) - middle_line_.vertex(1);
            dir_norm(0) = ab(1);
            dir_norm(1) = -ab(0);
            dir_norm(2) = 0;
            dir_norm = dir_norm.normalized();
        }
        Eigen::Vector3<T> line_dir = q1 - q2;
        T line_dist = line_dir.norm();
        // between top and bottom case
        if (line_dist < epi) {
            // if proj distance larger than radius
            if (dist > radius_) {
                return ClosestPoint<T, 3>{q1 + dir_norm * radius_, dir_norm};
            }
            // parallel dist
            Eigen::Vector3<T> para_pos = middle_line_.vertex(0);
            T para_dist = (para_pos - q1).norm();
            T d1 = (middle_line_.vertex(1) - q1).norm();
            if (d1 < para_dist) {
                para_dist = d1;
                para_pos = middle_line_.vertex(1);
            }
            T orth_dist = radius_ - dist;
            // orth dist less than para dist
            if (orth_dist < para_dist) {
                return ClosestPoint<T, 3>{q1 + dir_norm * radius_, dir_norm};
            }
            line_dir = para_pos - q1;
            return ClosestPoint<T, 3>{q1 + dir_norm * dist + line_dir, line_dir.normalized()};
        }
        // if proj distance larger than radius
        if (dist > radius_) {
            Eigen::Vector3<T> closest = q2 + dir_norm * radius_ + line_dir;
            return ClosestPoint<T, 3>{closest, (point - closest).normalized()};
        }
        return ClosestPoint<T, 3>{q1 + dir_norm * dist + line_dir, line_dir.normalized()};
    }
    /// \brief closest point on(in) cyliner relative to point, external point will be clamp to cyliner surface,
    /// internal point's closest point is itself
    ClosestPoint<T, 3> closestPointInVolume(const Eigen::Vector3<T> &point) const {
        // in volume, closest point is itself
        if (contain(point)) {
            return ClosestPoint<T, 3>{point, Eigen::Vector3<T>::Zero()};
        }
        return closestPointOnSurface(point);
    }
    /// \brief external is positive, internal is negative
    T signedDistance(const Eigen::Vector3<T> &point) const {
        Eigen::Vector3<T> q1 = middle_line_.closestPointOnSegment(point);
        Eigen::Vector3<T> q2 = middle_line_.toLine().closestPointOnLine(point);
        T epi = utils::epsilon<T>();
        Eigen::Vector3<T> dir = point - q2;
        T dist = dir.norm();
        Eigen::Vector3<T> dir_norm = dir.normalized();
        // zero distance
        if (dist < epi) {
            // select one direction which orth to line
            Eigen::Vector3<T> ab = middle_line_.vertex(0) - middle_line_.vertex(1);
            dir_norm(0) = ab(1);
            dir_norm(1) = -ab(0);
            dir_norm(2) = 0;
            dir_norm = dir_norm.normalized();
        }
        Eigen::Vector3<T> line_dir = q1 - q2;
        T line_dist = line_dir.norm();
        // between top and bottom case
        if (line_dist < epi) {
            // if proj distance larger than radius
            if (dist > radius_) {
                return dist - radius_;
            }
            // parallel dist
            Eigen::Vector3<T> para_pos = middle_line_.vertex(0);
            T para_dist = (para_pos - q1).norm();
            T d1 = (middle_line_.vertex(1) - q1).norm();
            if (d1 < para_dist) {
                para_dist = d1;
                para_pos = middle_line_.vertex(1);
            }
            T orth_dist = radius_ - dist;
            // orth dist less than para dist
            if (orth_dist < para_dist) {
                return -orth_dist;
            }
            line_dir = para_pos - q1;
            return -line_dir.norm();
        }
        // if proj distance larger than radius
        if (dist > radius_) {
            return dist - radius_;
        }
        return line_dist;
    }
    Eigen::Vector3<T> direction() const { return middle_line_.vertex(1) - middle_line_.vertex(0); }
    Eigen::Vector3<T> center() const { return (middle_line_.vertex(0) + middle_line_.vertex(1)) / 2; }
    const auto startPoint() const { return middle_line_.vertex(0); }
    const auto endPoint() const { return middle_line_.vertex(1); }
    const LineSegment<T, 3> &middleLine() const { return middle_line_; }
    T radius() const { return radius_; }
    auto startPoint() { return middle_line_.vertex(0); }
    auto endPoint() { return middle_line_.vertex(1); }
    LineSegment<T, 3> &middleLine() { return middle_line_; }
    T &radius() { return radius_; }
    T length() const { return middle_line_.length(); }

protected:
    // Medial line segment
    LineSegment<T, 3> middle_line_;
    T radius_;
};

using Cylinderf = Cylinder<float>;
using Cylinderd = Cylinder<double>;

} // namespace geometry
} // namespace vernon

#endif
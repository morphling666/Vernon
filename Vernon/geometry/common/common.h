#ifndef VERNON_COMMON_H
#define VERNON_COMMON_H

#include <cmath>
#include <eigen3/Eigen/Eigen>

namespace Vernon {
namespace Geometry {

/// \brief simplex, simplex-0 is point, simplex-1 is linesegemnt, simplex-2 is triangle,...
template <typename T, int DEGREE, int DIM> class Simplex {
public:
    Simplex() : _degree(DEGREE), _dim(DIM) { _data.setZero(); }
    void resize(int degree, int dim) {
        _degree = degree;
        _data.resize(dim, degree);
    }
    auto vertex(int i) { return _data.col(i); }
    const auto vertex(int i) const { return _data.col(i); }

protected:
    int _degree;
    int _dim;
    Eigen::Matrix<T, DIM, DEGREE> _data;
};

template <typename T> using SimplexX = Simplex<T, Eigen::Dynamic, Eigen::Dynamic>;
template <typename T, int DIM> using Point = Eigen::Vector<T, DIM>;

template <typename T, int DIM> struct ClosestPoint {
    Eigen::Vector<T, DIM> point;
    Eigen::Vector<T, DIM> direction;
};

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
    bool contain(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> offset = point - _center;
        // R * coord + center = point
        Eigen::Vector<T, DIM> coord = _orient.transpose() * offset;
        for (int i = 0; i < DIM; ++i) {
            if (std::abs(coord(i)) > (_size(i) / 2))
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
        T epi = 1e-8;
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

template <typename T, int DIM> class Sphere {
public:
    Sphere(T radius, Eigen::Vector<T, DIM> center = Eigen::Vector<T, DIM>::Zero())
        : _center(std::move(center)), _radius(radius) {}
    // S_n = (2 * pi^(n/2) / gamma(n/2)) r ^(n-1)
    T surfaceArea() const { return (2 * std::pow(M_PI, DIM / 2) * std::pow(_radius, DIM - 1)) / std::tgamma(DIM / 2); }
    // V_n = (pi^(n/2) / gamma(n/2 + 1)) r ^n
    T volume() const { return std::pow(M_PI, DIM / 2) * std::pow(_radius, DIM) / std::tgamma(DIM / 2 + 1); }
    bool contain(const Eigen::Vector<T, DIM> &point) const {
        if ((point - _center).norm() > _radius)
            return false;
        return true;
    }
    /// \brief closest point on sphere relative to point
    ClosestPoint<T, DIM> closestPointOnSurface(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> q;
        Eigen::Vector<T, DIM> dir = point - _center;
        Eigen::Vector<T, DIM> dir_norm = dir.normalized();
        T epi = 1e-8;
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
        T epi = 1e-8;
        if (dir.isZero(epi) || dir.norm() < (_radius + epi)) {
            // internal point
            return ClosestPoint<T, DIM>{point, Eigen::Vector<T, DIM>::Zero()};
        }
        return ClosestPoint<T, DIM>{_center + _radius * dir.normalized(), dir.normalized()};
    }
    T radius() const { return _radius; }
    const Eigen::Vector<T, DIM> &center() const { return _center; }

protected:
    Eigen::Vector<T, DIM> _center;
    T _radius;
};

template <typename T, int DIM> struct Cylinder {
    Eigen::Vector<T, DIM> center;
    Eigen::Vector<T, DIM> direction;
    T length;
    T radius;
};

template <typename T, int DIM> struct Ray {
    Eigen::Vector<T, DIM> getHitPos(T t) const { return position + t * direction; }
    Eigen::Vector<T, DIM> position;
    Eigen::Vector<T, DIM> direction;
};

template <typename T> struct RayIntersection {
    bool is_hit = false;
    T t = 0;
};

using RayIntersectionf = RayIntersection<float>;
using RayIntersectiond = RayIntersection<double>;

enum class ShapeRelation { Contain, Intersection, Detached };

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
    // might not be unit normal
    Eigen::Vector<T, DIM> normal;
    T distance;
};

/// \brief line segment with endpoint
template <typename T, int DIM> class LineSegment : public Simplex<T, 2, DIM> {
public:
    LineSegment(Eigen::Vector<T, DIM> a, Eigen::Vector<T, DIM> b) : Simplex<T, 2, DIM>() {
        Simplex<T, 2, DIM>::_data.col(0) = std::move(a);
        Simplex<T, 2, DIM>::_data.col(1) = std::move(b);
    }
    T length() const { return (Simplex<T, 2, DIM>::vertex(0) - Simplex<T, 2, DIM>::vertex(1)).norm(); }
    /// \brief get the closest point on segment to point
    /// line d(t) = (1 - t) * a + t * b = a + t * (b - a), the projection point must on line
    /// ab = b - a
    /// t = (p - a).dot(ab) / ab.dot(ab)
    /// q = a + t * ab
    Eigen::Vector<T, DIM> closestPointOnSegment(const Eigen::Vector<T, DIM> &point) const {
        const Eigen::Vector<T, DIM> &endpoint0 = Simplex<T, 2, DIM>::vertex(0);
        const Eigen::Vector<T, DIM> &endpoint1 = Simplex<T, 2, DIM>::vertex(1);
        Eigen::Vector<T, DIM> ab = endpoint1 - endpoint0;
        T t = (point - endpoint0).dot(ab);
        if (t <= 0) {
            return endpoint0;
        } else {
            T denom = ab.dot(ab);
            if (t >= denom) {
                return endpoint1;
            } else {
                t /= denom;
                return endpoint0 + t * ab;
            }
        }
    }
    /// \brief closest two points between this and line, point 1 on this and point2 on line
    LineSegment closestPointsBetweenSegments(const LineSegment &line) const {
        const Eigen::Vector<T, DIM> &endpoint0 = Simplex<T, 2, DIM>::vertex(0);
        const Eigen::Vector<T, DIM> &endpoint1 = Simplex<T, 2, DIM>::vertex(1);

        Eigen::Vector<T, DIM> d1 = endpoint0 - endpoint1;
        Eigen::Vector<T, DIM> d2 = line.vertex(0) - line.vertex(1);
        Eigen::Vector<T, DIM> r = endpoint0 - line.vertex(0);
        T a = d1.dot(d1);
        T e = d2.dot(d2);
        T f = d2.dot(r);

        T s, t;
        T EPSILON = 1e-8;

        Eigen::Vector<T, DIM> c1, c2;
        // Check if either segment length is zero
        if (a <= EPSILON && e <= EPSILON) {
            s = t = 0.0;
            c1 = endpoint0;
            c2 = line.vertex(0);
            return LineSegment(std::move(c1), std::move(c2));
        }

        if (a <= EPSILON) {
            s = 0.0;
            t = f / e;
            t = std::clamp<T>(t, 0.0, 1.0);
        } else {
            T c = d1.dot(r);
            if (e <= EPSILON) {
                t = 0.0;
                s = std::clamp<T>(-c / a, 0.0, 1.0);
            } else {
                T b = d1.dot(d2);
                T denom = a * e - b * b;
                if (denom != 0.0) {
                    s = std::clamp<T>((b * f - c * e) / denom, 0.0, 1.0);
                } else {
                    s = 0.0;
                }
                t = (b * s + f) / e;
                t = std::clamp<T>(t, 0.0, 1.0);

                if (t < 0.0) {
                    t = 0.0;
                    s = std::clamp<T>(-c / a, 0.0, 1.0);
                } else if (t > 1.0) {
                    t = 1.0;
                    s = std::clamp<T>((b - c) / a, 0.0, 1.0);
                }
            }
        }

        c1 = endpoint0 + d1 * s;
        c2 = line.vertex(0) + d2 * t;
        return LineSegment(std::move(c1), std::move(c2));
    }
    /// \brief dist = p - q = t * n, dist.norm() = t * n.norm()
    T signedDistance(const Eigen::Vector<T, DIM> &point) const { return (closestPointOnSegment(point) - point).norm(); }
    bool parallel(const LineSegment &line) const {
        Eigen::Vector<T, DIM> ab1 = Simplex<T, 2, DIM>::vertex(0) - Simplex<T, 2, DIM>::vertex(1);
        Eigen::Vector<T, DIM> ab2 = line.vertex(0) - line.vertex(1);
        T EPSILON = 1e-8;
        return ab1.cross(ab2).isZero(EPSILON);
    }
};

template <typename T, int DIM> class Capsule {
public:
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

/// \brief triangle in DIM space
template <typename T, int DIM> class Triangle : public Simplex<T, 3, DIM> {
public:
    Triangle(Eigen::Vector<T, DIM> a, Eigen::Vector<T, DIM> b, Eigen::Vector<T, DIM> c) : Simplex<T, 3, DIM>() {
        // static_assert("Triangle vertex dimension should not less than 2", DIM >= 2);
        static_assert(DIM >= 2, "Triangle vertex dimension should not less than 2");
        Eigen::Vector<T, DIM> ab = b - a;
        Eigen::Vector<T, DIM> ac = c - a;
        // make sure non-degenerate
        assert(std::abs(ab.dot(ac)) > 1e-6);
        if constexpr (DIM == 3) {
            _normal = ab.cross(ac).normalized();
        } else if constexpr (DIM > 3) {
            // mat * _normal = 0
            Eigen::Matrix<T, 2, DIM> mat;
            mat.row(0) = ab.transpose();
            mat.row(1) = ac.transpose();

            Eigen::Matrix<T, 2, DIM - 2> b = Eigen::Matrix<T, 2, DIM - 2>::Zero();
            Eigen::JacobiSVD<Eigen::MatrixX<T>> svd(mat, Eigen::ComputeFullV);

            // Extract the null space basis vectors
            _normal = svd.matrixV().rightCols(DIM - 2);
        }

        Simplex<T, 3, DIM>::_data.col(0) = std::move(a);
        Simplex<T, 3, DIM>::_data.col(1) = std::move(b);
        Simplex<T, 3, DIM>::_data.col(2) = std::move(c);
    }
    const Eigen::Matrix<T, DIM, DIM - 2> &normal() const { return _normal; }

protected:
    Eigen::Matrix<T, DIM, DIM - 2> _normal;
};

template <typename T, int DIM> class Tetrahedron : public Simplex<T, 4, DIM> {
public:
    Tetrahedron(Eigen::Vector<T, DIM> a, Eigen::Vector<T, DIM> b, Eigen::Vector<T, DIM> c, Eigen::Vector<T, DIM> d)
        : Simplex<T, 4, DIM>() {
        Simplex<T, 4, DIM>::_data.col(0) = std::move(a);
        Simplex<T, 4, DIM>::_data.col(1) = std::move(b);
        Simplex<T, 4, DIM>::_data.col(2) = std::move(c);
        Simplex<T, 4, DIM>::_data.col(3) = std::move(d);
    }
};

template <typename T> T sign(T x) {
    T epi = 1e-8;
    if (std::abs(x) < epi)
        return 0.0;
    else if (x > epi)
        return 1.0;
    else
        return -1.0;
}

template <typename T> void getTBFromN(const Eigen::Vector3<T> &n, Eigen::Vector3<T> &t, Eigen::Vector3<T> &b) {
    T sign_ = sign(n.z());
    if (std::abs(n.z()) < 1e-8) {
        sign_ = 1.0;
    }
    T a1 = -1.0 / (sign_ + n.z());
    T a2 = n.x() * n.y() * a1;
    t = Eigen::Vector3<T>(1.0 + sign_ * n.x() * n.x() * a1, sign_ * a2, -sign_ * n.x());
    b = Eigen::Vector3<T>(a2, sign_ + n.y() * n.y() * a1, -n.y());
}

template <typename T> using Ray2 = Ray<T, 2>;
template <typename T> using Ray3 = Ray<T, 3>;
using Ray2f = Ray2<float>;
using Ray2d = Ray2<double>;
using Ray3f = Ray3<float>;
using Ray3d = Ray3<double>;

template <typename T> using Box2 = Box<T, 2>;
template <typename T> using Box3 = Box<T, 3>;
using Box2f = Box2<float>;
using Box2d = Box2<double>;
using Box3f = Box3<float>;
using Box3d = Box3<double>;

template <typename T> using Sphere2 = Sphere<T, 2>;
template <typename T> using Sphere3 = Sphere<T, 3>;
using Sphere2f = Sphere2<float>;
using Sphere2d = Sphere2<double>;
using Sphere3f = Sphere3<float>;
using Sphere3d = Sphere3<double>;

template <typename T> using Cylinder2 = Cylinder<T, 2>;
template <typename T> using Cylinder3 = Cylinder<T, 3>;
using Cylinder2f = Cylinder2<float>;
using Cylinder2d = Cylinder2<double>;
using Cylinder3f = Cylinder3<float>;
using Cylinder3d = Cylinder3<double>;

template <typename T> using Capsule2 = Capsule<T, 2>;
template <typename T> using Capsule3 = Capsule<T, 3>;
using Capsule2f = Capsule2<float>;
using Capsule2d = Capsule2<double>;
using Capsule3f = Capsule3<float>;
using Capsule3d = Capsule3<double>;

} // namespace Geometry
} // namespace Vernon

#endif
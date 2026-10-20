#pragma once
#ifndef VERNON_GEOMETRY_COMMON_COMMON_HPP
#define VERNON_GEOMETRY_COMMON_COMMON_HPP
#include "macro.h"
#include "utils/common.hpp"
#include "utils/option.hpp"
#include "utils/types.h"
#include "utils/utils.h"

#include <algorithm>

namespace vernon::geometry {

/// \brief simplex, simplex-0 is point, simplex-1 is linesegemnt, simplex-2 is triangle,...
template <typename T, int DEGREE, int DIM> class Simplex {
public:
    Simplex() = default;
    void resize(int degree, int dim) {
        degree_ = degree;
        data_.resize(dim, degree + 1);
    }
    /// \brief reference to i-th vertex (column); use pos = vertex(i) to read, vertex(i) = pos to write. Valid index
    /// 0..DEGREE.
    auto vertex(int i) { return data_.col(i); }
    /// \brief const reference to i-th vertex.
    const auto vertex(int i) const { return data_.col(i); }

    static bool isDegenerate(const Eigen::Matrix<T, DIM, DEGREE + 1> &vertices) {
        static_assert(DEGREE >= 1, "Simplex degree must be at least 1");
        Eigen::Matrix<T, DIM, DEGREE> edges;
        for (int i = 0; i < DEGREE; ++i) {
            edges.col(i) = vertices.col(i + 1) - vertices.col(0);
        }
        Eigen::Matrix<T, DEGREE, DEGREE> gram = edges.transpose() * edges;
        Eigen::FullPivLU<Eigen::Matrix<T, DEGREE, DEGREE>> lu(gram);

        return lu.rank() < DEGREE;
    }

protected:
    int degree_{DEGREE};
    int dim_{DIM};
    Eigen::Matrix<T, DIM, DEGREE + 1> data_{Eigen::Matrix<T, DIM, DEGREE + 1>::Zero()};
};

template <typename T> using SimplexX = Simplex<T, Eigen::Dynamic, Eigen::Dynamic>;
template <typename T, int DIM> using Point = Eigen::Vector<T, DIM>;

template <typename T, int DIM> struct ClosestPoint {
    Eigen::Vector<T, DIM> point;
    Eigen::Vector<T, DIM> direction;
};

template <typename T, int DIM> class Ray {
public:
    Ray(Eigen::Vector<T, DIM> position, const Eigen::Vector<T, DIM> &direction)
        : position_(std::move(position)), direction_(direction.normalized()) {}
    Eigen::Vector<T, DIM> getHitPos(T t) const { return position_ + t * direction_; }
    Eigen::Vector<T, DIM> &position() { return position_; }
    const Eigen::Vector<T, DIM> &position() const { return position_; }
    void setDirection(const Eigen::Vector<T, DIM> &direction) { direction_ = direction.normalized(); }
    const Eigen::Vector<T, DIM> &direction() const { return direction_; }

private:
    Eigen::Vector<T, DIM> position_;
    Eigen::Vector<T, DIM> direction_;
};

template <typename T> using Ray2 = Ray<T, 2>;
template <typename T> using Ray3 = Ray<T, 3>;
using Ray2f = Ray2<float>;
using Ray2d = Ray2<double>;
using Ray3f = Ray3<float>;
using Ray3d = Ray3<double>;

template <typename T> struct RayIntersection {
    // for polymorphsim
    RayIntersection(bool hit = false, T dist = 0) : is_hit(hit), t(dist) {}
    virtual ~RayIntersection() = default;
    bool is_hit{false};
    T t{0};
};

using RayIntersectionf = RayIntersection<float>;
using RayIntersectiond = RayIntersection<double>;

using RayIntersectFunction = std::function<void(const Ray3f &, RayIntersectionf &)>;

/// \brief relationship between two set (such as geometry surface/volume)
enum class SetRelation { Contain, Intersect, Disjoint };

using ShapeRelation = SetRelation;

struct ShapeRelationResult {
    std::vector<ShapeRelation> relation;
};

template <typename T, int DIM> class Line {
public:
    Line(const Eigen::Vector<T, DIM> &direction, Eigen::Vector<T, DIM> point)
        : direction_(direction.normalized()), point_(std::move(point)) {}
    /// \brief get the closest point on line to point
    /// the point on line is a, and target point is b,
    /// ab = b - a
    /// t = direction.dot(ab)
    /// q = a + t * direction
    Eigen::Vector<T, DIM> closestPointOnLine(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> ab = point - point_;
        T dist = ab.dot(direction_);
        return point_ + dist * direction_;
    }
    const Eigen::Vector<T, DIM> &direction() const { return direction_; }

private:
    Eigen::Vector<T, DIM> direction_;
    Eigen::Vector<T, DIM> point_;
};

/// \brief line segment with endpoint
template <typename T, int DIM> class LineSegment : public Simplex<T, 1, DIM> {
public:
    LineSegment(Eigen::Vector<T, DIM> a, Eigen::Vector<T, DIM> b) : Simplex<T, 1, DIM>() {
        Simplex<T, 1, DIM>::data_.col(0) = std::move(a);
        Simplex<T, 1, DIM>::data_.col(1) = std::move(b);
    }
    T length() const { return (Simplex<T, 1, DIM>::vertex(0) - Simplex<T, 1, DIM>::vertex(1)).norm(); }
    /// \brief get the closest point on segment to point
    /// line d(t) = (1 - t) * a + t * b = a + t * (b - a), the projection point must on line
    /// ab = b - a
    /// t = (p - a).dot(ab) / ab.dot(ab)
    /// q = a + t * ab
    Eigen::Vector<T, DIM> closestPointOnSegment(const Eigen::Vector<T, DIM> &point) const {
        const Eigen::Vector<T, DIM> &endpoint0 = Simplex<T, 1, DIM>::vertex(0);
        const Eigen::Vector<T, DIM> &endpoint1 = Simplex<T, 1, DIM>::vertex(1);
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
        const Eigen::Vector<T, DIM> &endpoint0 = Simplex<T, 1, DIM>::vertex(0);
        const Eigen::Vector<T, DIM> &endpoint1 = Simplex<T, 1, DIM>::vertex(1);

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
        Eigen::Vector<T, DIM> ab1 = Simplex<T, 1, DIM>::vertex(0) - Simplex<T, 1, DIM>::vertex(1);
        Eigen::Vector<T, DIM> ab2 = line.vertex(0) - line.vertex(1);
        T EPSILON = 1e-8;
        return ab1.cross(ab2).isZero(EPSILON);
    }
    Line<T, DIM> toLine() const {
        return Line<T, DIM>(Simplex<T, 1, DIM>::vertex(0) - Simplex<T, 1, DIM>::vertex(1),
                            Simplex<T, 1, DIM>::vertex(1));
    }
};

/// \brief triangle in DIM space
template <typename T, int DIM> class Triangle : public Simplex<T, 2, DIM> {
public:
    Triangle(Eigen::Vector<T, DIM> a, Eigen::Vector<T, DIM> b, Eigen::Vector<T, DIM> c) : Simplex<T, 2, DIM>() {
        // static_assert("Triangle vertex dimension should not less than 2", DIM >= 2);
        static_assert(DIM >= 2, "Triangle vertex dimension should not less than 2");
        Eigen::Vector<T, DIM> ab = b - a;
        Eigen::Vector<T, DIM> ac = c - a;

        if constexpr (DIM == 3) {
            normal_ = ab.cross(ac).normalized();
        } else if constexpr (DIM > 3) {
            // mat * normal_ = 0
            Eigen::Matrix<T, 2, DIM> mat;
            mat.row(0) = ab.transpose();
            mat.row(1) = ac.transpose();

            Eigen::Matrix<T, 2, DIM - 2> b = Eigen::Matrix<T, 2, DIM - 2>::Zero();
            Eigen::JacobiSVD<Eigen::MatrixX<T>> svd(mat, Eigen::ComputeFullV);

            // Extract the null space basis vectors
            normal_ = svd.matrixV().rightCols(DIM - 2);
        }

        Simplex<T, 2, DIM>::data_.col(0) = std::move(a);
        Simplex<T, 2, DIM>::data_.col(1) = std::move(b);
        Simplex<T, 2, DIM>::data_.col(2) = std::move(c);
    }
    const Eigen::Matrix<T, DIM, DIM - 2> &normal() const { return normal_; }
    T area() const {
        Eigen::Vector<T, DIM> u = Simplex<T, 2, DIM>::data_.col(1) - Simplex<T, 2, DIM>::data_.col(0);
        Eigen::Vector<T, DIM> v = Simplex<T, 2, DIM>::data_.col(2) - Simplex<T, 2, DIM>::data_.col(0);
        if constexpr (DIM == 2) {
            return T(0.5) * std::abs((u.x() * v.y()) - (u.y() * v.x()));
        } else if constexpr (DIM == 3) {
            return T(0.5) * u.cross(v).norm();
        } else {
            Eigen::Matrix<T, 2, 2> G;
            G(0, 0) = u.dot(u);
            G(0, 1) = u.dot(v);
            G(1, 0) = v.dot(u);
            G(1, 1) = v.dot(v);
            // The Gram determinant cancels catastrophically near degeneracy and can round below zero.
            return T(0.5) * std::sqrt(std::max(G.determinant(), T(0)));
        }
    }

private:
    Eigen::Matrix<T, DIM, DIM - 2> normal_;
};

template <typename T> using Triangle2 = Triangle<T, 2>;
template <typename T> using Triangle3 = Triangle<T, 3>;
using Triangle2f = Triangle2<float>;
using Triangle2d = Triangle2<double>;
using Triangle3f = Triangle3<float>;
using Triangle3d = Triangle3<double>;

template <typename T, int DIM> class Tetrahedron : public Simplex<T, 3, DIM> {
public:
    Tetrahedron(Eigen::Vector<T, DIM> a, Eigen::Vector<T, DIM> b, Eigen::Vector<T, DIM> c, Eigen::Vector<T, DIM> d)
        : Simplex<T, 3, DIM>() {
        Simplex<T, 3, DIM>::data_.col(0) = std::move(a);
        Simplex<T, 3, DIM>::data_.col(1) = std::move(b);
        Simplex<T, 3, DIM>::data_.col(2) = std::move(c);
        Simplex<T, 3, DIM>::data_.col(3) = std::move(d);
    }
};

template <int DIM> struct SupportVertex {
    bool operator==(const SupportVertex &v) const noexcept {
        if (vertex_id && v.vertex_id) {
            // mesh vertex id
            return vertex_id.unwrap() == v.vertex_id.unwrap();
        } else if (!vertex_id && !v.vertex_id) {
            // analytic shape
            return pos.isApprox(v.pos);
        }
        return false;
    }
    // h(v) = min {x.dot(v), x \in convex }
    double result{0};
    // The solution of h(v)
    Eigen::Vector<double, DIM> pos{Eigen::Vector<double, DIM>::Zero()};
    // If not analytic shape(box/sphere/capsule and etc), it has vertex id
    Option<int> vertex_id;
};

/// \brief get tagent and bitagent from normal
/// \param normal: normal should be normalized
/// \return tagent and bitagent
template <typename T> std::pair<Eigen::Vector3<T>, Eigen::Vector3<T>> getTBFromN(const Eigen::Vector3<T> &normal) {
    T sign_z = utils::sign(normal.z());
    if (std::abs(normal.z()) < 1e-8) {
        sign_z = 1.0;
    }
    T a1 = -1.0 / (sign_z + normal.z());
    T a2 = normal.x() * normal.y() * a1;
    // return tagent and bitagent
    return {Eigen::Vector3<T>(1.0 + sign_z * normal.x() * normal.x() * a1, sign_z * a2, -sign_z * normal.x()),
            Eigen::Vector3<T>(a2, sign_z + normal.y() * normal.y() * a1, -normal.y())};
}

/// \brief Function to generate n-1 orthogonal vectors to a given n-dimensional normal vector
/// \param normal: should be an unit vector
/// \return n-1 othogonal vectors
template <typename T, int DIM>
std::array<Eigen::Vector<T, DIM>, DIM - 1> getOrthogonalVectors(const Eigen::Vector<T, DIM> &normal) {
    int ortho_size = 0;
    std::array<Eigen::Vector<T, DIM>, DIM - 1> orthogonal_vectors;

    // Step 1: Generate an initial set of arbitrary independent vectors (using the identity matrix)
    Eigen::Matrix<T, DIM, DIM> initial_vectors =
        Eigen::Matrix<T, DIM, DIM>::Identity(); // Identity matrix as initial basis

    // Step 2: Apply the Gram-Schmidt process to ensure orthogonality
    for (int i = 0; i < DIM; ++i) {
        Eigen::Vector<T, DIM> candidate = initial_vectors.col(i); // Take one of the independent vectors

        // Check if this candidate vector is linearly independent (not collinear with the normal vector)
        if (normal.dot(candidate) != 0.0) {
            // Make the candidate orthogonal to the normal vector
            candidate -= (candidate.dot(normal) / normal.dot(normal)) * normal;
        }

        // Now, orthogonalize the candidate vector against all previously calculated orthogonal vectors
        for (int j = 0; j < ortho_size; ++j) {
            auto &vec = orthogonal_vectors[j];
            candidate -= (candidate.dot(vec) / vec.dot(vec)) * vec; // Subtract the projection of "vec" on the candidate
        }

        // Normalize the candidate vector
        if (candidate.norm() > 1e-8) { // Avoid adding zero vectors after orthogonalization
            candidate.normalize();
            orthogonal_vectors[ortho_size++] = std::move(candidate); // Store the final orthogonal vector
        }

        // Stop when we have n-1 orthogonal vectors
        if (ortho_size == DIM - 1) {
            break;
        }
    }

    return orthogonal_vectors;
}

} // namespace vernon::geometry

namespace std {

template <int DIM> struct hash<vernon::geometry::SupportVertex<DIM>> {
    std::size_t operator()(const vernon::geometry::SupportVertex<DIM> &v) const noexcept {
        size_t seed = 0;
        if (v.vertex_id) {
            vernon::hashCombine(seed, v.vertex_id.unwrap());
        } else {
            vernon::hashCombine(seed, v.pos);
        }
        return seed;
    }
};

} // namespace std

#endif
#ifndef VERNON_BOUND_H
#define VERNON_BOUND_H

#include "box.hpp"
#include "sphere.hpp"
#include "utils/rec_base.hpp"

#include <Eigen/Eigen>
#include <typeindex>
#include <variant>
#include <vector>

namespace vernon {
namespace geometry {

template <typename T, int DIM> class AxisAlignedBound;
template <typename T, int DIM> class SphereBound;

/// \brief bound set for storing aabb, sbb,..., each type can only exist zero or one object in set
template <typename T, int DIM> class BoundSet : public utils::TypeSet<AxisAlignedBound<T, DIM>, SphereBound<T, DIM>> {
public:
    using base_t = utils::TypeSet<AxisAlignedBound<T, DIM>, SphereBound<T, DIM>>;
    void Union(const BoundSet &bound) {
        Union<AxisAlignedBound<T, DIM>>(bound.template get<AxisAlignedBound<T, DIM>>());
        Union<SphereBound<T, DIM>>(bound.template get<SphereBound<T, DIM>>());
    }
    template <typename BoundT> void Union(const BoundT &bound) {
        BoundT *b1 = base_t::template get<BoundT>();
        if (!b1) {
            base_t::template emplace<BoundT>(bound);
        } else {
            b1->Union(bound);
        }
    }
    template <typename BoundT> RayIntersection<T> rayIntersection(const Ray<T, DIM> &ray) const {
        if (auto bound = base_t::template get<BoundT>()) {
            return bound->rayIntersection(ray);
        }
        // BoundT not exist, return not hit
        return RayIntersection<T>{false, 0};
    }

protected:
    template <typename BoundT> void Union(const BoundT *bound) {
        if (bound) {
            Union(*bound);
        }
    }
};

template <typename T, int DIM> class AxisAlignedBound : public Box<T, DIM> {
public:
    AxisAlignedBound() : Box<T, DIM>(Eigen::Vector<T, DIM>::Zero(), Eigen::Vector<T, DIM>::Zero()) {
        min_vertex = std::numeric_limits<T>::max() * Eigen::Vector<T, DIM>::Ones();
        max_vertex = std::numeric_limits<T>::lowest() * Eigen::Vector<T, DIM>::Ones();
    }
    AxisAlignedBound(Eigen::Vector<T, DIM> min_v, Eigen::Vector<T, DIM> max_v)
        : Box<T, DIM>(max_v - min_v, (min_v + max_v) / 2), min_vertex(std::move(min_v)), max_vertex(std::move(max_v)) {}
    template <typename Iterator, typename ValueFunc>
    AxisAlignedBound(Iterator begin, Iterator end, ValueFunc func) : Box<T, DIM>(Eigen::Vector<T, DIM>::Zero()) {
        buildBound(begin, end, func);
    }
    template <typename Iterator>
    AxisAlignedBound(Iterator begin, Iterator end) : Box<T, DIM>(Eigen::Vector<T, DIM>::Zero()) {
        buildBound(begin, end);
    }
    /// \brief build bound from iteratable container
    template <typename Iterator> void buildBound(Iterator begin, Iterator end) {
        std::vector<T> min_dim(DIM, std::numeric_limits<T>::max());
        std::vector<T> max_dim(DIM, std::numeric_limits<T>::lowest());
        for (Iterator it = begin; it != end; ++it) {
            Eigen::Vector<T, DIM> point = *it;
            for (int i = 0; i < DIM; ++i) {
                min_dim[i] = min_dim[i] < point(i) ? min_dim[i] : point(i);
                max_dim[i] = max_dim[i] > point(i) ? max_dim[i] : point(i);
            }
        }
        for (int i = 0; i < DIM; ++i) {
            min_vertex(i) = min_dim[i];
            max_vertex(i) = max_dim[i];
        }
        Box<T, DIM>::center_ = (min_vertex + max_vertex) / 2;
        Box<T, DIM>::size_ = max_vertex - min_vertex;
    }
    template <typename Iterator, typename ValueFunc> void buildBound(Iterator begin, Iterator end, ValueFunc func) {
        std::vector<T> min_dim(DIM, std::numeric_limits<T>::max());
        std::vector<T> max_dim(DIM, std::numeric_limits<T>::lowest());
        for (Iterator it = begin; it != end; ++it) {
            Eigen::Vector<T, DIM> point = func(it);
            for (int i = 0; i < DIM; ++i) {
                min_dim[i] = min_dim[i] < point(i) ? min_dim[i] : point(i);
                max_dim[i] = max_dim[i] > point(i) ? max_dim[i] : point(i);
            }
        }
        for (int i = 0; i < DIM; ++i) {
            min_vertex(i) = min_dim[i];
            max_vertex(i) = max_dim[i];
        }
        Box<T, DIM>::center_ = (min_vertex + max_vertex) / 2;
        Box<T, DIM>::size_ = max_vertex - min_vertex;
    }
    /// \brief build bound directly with min and max vertex
    void buildBound(Eigen::Vector<T, DIM> min_v, Eigen::Vector<T, DIM> max_v) {
        min_vertex = std::move(min_v);
        max_vertex = std::move(max_v);
        Box<T, DIM>::center_ = (min_vertex + max_vertex) / 2;
        Box<T, DIM>::size_ = max_vertex - min_vertex;
    }
    bool valid() const {
        for (int i = 0; i < DIM; ++i)
            if (max_vertex(i) < min_vertex(i))
                return false;
        return true;
    }
    T length(int dim) const { return Box<T, DIM>::size_(dim); }
    int longestDim() const {
        T tmp_len = 0;
        int index = 0;
        for (int i = 0; i < DIM; ++i) {
            if (length(i) > tmp_len) {
                index = i;
                tmp_len = length(i);
            }
        }
        return index;
    }
    void Union(const AxisAlignedBound &aabb) {
        if (!aabb.valid())
            return;
        for (int i = 0; i < DIM; ++i) {
            min_vertex(i) = minVertex()(i) < aabb.minVertex()(i) ? minVertex()(i) : aabb.minVertex()(i);
            max_vertex(i) = maxVertex()(i) > aabb.maxVertex()(i) ? maxVertex()(i) : aabb.maxVertex()(i);
        }
        Box<T, DIM>::center_ = (min_vertex + max_vertex) / 2;
        Box<T, DIM>::size_ = max_vertex - min_vertex;
    }
    void Union(const Eigen::Vector<T, DIM> &point) {
        for (int i = 0; i < DIM; ++i) {
            min_vertex(i) = minVertex()(i) < point(i) ? minVertex()(i) : point(i);
            max_vertex(i) = maxVertex()(i) > point(i) ? maxVertex()(i) : point(i);
        }
        Box<T, DIM>::center_ = (min_vertex + max_vertex) / 2;
        Box<T, DIM>::size_ = max_vertex - min_vertex;
    }

    /// \brief normalize a point relative to aabb, min_v will be 0-vector, max_v will be 1-vector
    Eigen::Vector<T, DIM> normalization(const Eigen::Vector<T, DIM> &point) const {
        Eigen::Vector<T, DIM> offset = point - min_vertex;
        T epsilon = 1e-8;
        for (int i = 0; i < DIM; ++i) {
            // avoid divide by zero
            offset(i) /= (length(i) + epsilon);
        }
        return offset;
    }
    bool inBound(const Eigen::Vector<T, DIM> &point, T tolerance = 1e-6) const { return Box<T, DIM>::contain(point); }
    /// \brief corners of n-d aabb
    std::array<Eigen::Vector<T, DIM>, 1 << DIM> getCorners() const {
        std::array<Eigen::Vector<T, DIM>, 1 << DIM> corners;
        for (int i = 0; i < (1 << DIM); ++i) {

            for (int dim = 0; dim < DIM; ++dim) {
                // 检查第dim位是0还是1
                if ((i >> dim) & 1) {
                    corners[i](dim) = max_vertex(dim); // 位为1，取最大值
                } else {
                    corners[i](dim) = min_vertex(dim); // 位为0，取最小值
                }
            }
        }
        return corners;
    }
    AxisAlignedBound getTransformed(const Eigen::Matrix<T, DIM + 1, DIM + 1> &transform) const {
        std::array<Eigen::Vector<T, DIM>, 1 << DIM> corners = getCorners();
        Eigen::Vector<T, DIM> min_v;
        Eigen::Vector<T, DIM> max_v;
        for (int i = 0; i < DIM; ++i) {
            min_v[i] = std::numeric_limits<T>::max();
            max_v[i] = std::numeric_limits<T>::lowest();
        }

        // 变换每个角点
        for (const auto &corner : corners) {
            // 转换为齐次坐标
            Eigen::Vector<T, DIM + 1> homo_corner = Eigen::Vector<T, DIM + 1>::Ones();
            homo_corner.template segment<DIM>(0) = corner;

            // 应用变换
            Eigen::Vector<T, DIM + 1> trans_homo_corner = transform * homo_corner;

            // 转换为非齐次坐标并更新边界
            Eigen::Vector<T, DIM> transformed_corner;
            for (int i = 0; i < DIM; ++i) {
                transformed_corner[i] = trans_homo_corner[i];
                min_v[i] = std::min(min_v[i], transformed_corner[i]);
                max_v[i] = std::max(max_v[i], transformed_corner[i]);
            }
        }

        return AxisAlignedBound(min_v, max_v);
    }
    /// \brief Ray-AABB intersection via slab method; robust for any ray direction and box.
    RayIntersection<T> rayIntersection(const Ray<T, DIM> &ray) const {
        const T eps = static_cast<T>(1e-9);
        T t_min = std::numeric_limits<T>::lowest();
        T t_max = std::numeric_limits<T>::max();
        const auto &pos = ray.position();
        const auto &dir = ray.direction();

        if (inBound(pos)) {
            return RayIntersection<T>{true, 0};
        }

        for (int i = 0; i < DIM; ++i) {
            T d = dir(i);
            T o = pos(i);
            if (std::abs(d) < eps) {
                if (o < min_vertex(i) || o > max_vertex(i))
                    return RayIntersection<T>{false, 0};
                continue;
            }
            T t0 = (min_vertex(i) - o) / d;
            T t1 = (max_vertex(i) - o) / d;
            if (t0 > t1) {
                std::swap(t0, t1);
            }
            t_min = t_min > t0 ? t_min : t0;
            t_max = t_max < t1 ? t_max : t1;
            if (t_min > t_max) {
                return RayIntersection<T>{false, 0};
            }
        }
        T hit_t = t_min >= 0 ? t_min : t_max;
        return RayIntersection<T>{hit_t >= 0, hit_t >= 0 ? hit_t : 0};
    }
    bool boundIntersection(const AxisAlignedBound<T, DIM> &bound) const {
        for (int i = 0; i < DIM; ++i) {
            if (max_vertex(i) < bound.min_vertex(i) || bound.max_vertex(i) < min_vertex(i))
                return false;
        }
        return true;
    }
    bool boundIntersection(const SphereBound<T, DIM> &bound) const;

    template <typename DT> AxisAlignedBound<DT, DIM> cast() const {
        return AxisAlignedBound<DT, DIM>(min_vertex.template cast<DT>().eval(), max_vertex.template cast<DT>().eval());
    }

    const Eigen::Vector<T, DIM> &minVertex() const { return min_vertex; }
    const Eigen::Vector<T, DIM> &maxVertex() const { return max_vertex; }

private:
    Eigen::Vector<T, DIM> min_vertex;
    Eigen::Vector<T, DIM> max_vertex;
};

template <typename T, int DIM> class SphereBound : public Sphere<T, DIM> {
public:
    SphereBound() : Sphere<T, DIM>(std::numeric_limits<T>::lowest()) {}
    SphereBound(T radius, Eigen::Vector<T, DIM> center = Eigen::Vector<T, DIM>::Zero())
        : Sphere<T, DIM>(radius, std::move(center)) {}
    template <typename Iterator> SphereBound(Iterator begin, Iterator end) : Sphere<T, DIM>(0) {
        buildBound(begin, end);
    }
    template <typename Iterator, typename ValueFunc>
    SphereBound(Iterator begin, Iterator end, ValueFunc func) : Sphere<T, DIM>(0) {
        buildBound(begin, end, func);
    }
    template <typename Iterator> void buildBound(Iterator begin, Iterator end) {
        Eigen::Vector<T, DIM> min_dim = Eigen::Vector<T, DIM>::Ones() * std::numeric_limits<T>::max();
        Eigen::Vector<T, DIM> max_dim = Eigen::Vector<T, DIM>::Ones() * std::numeric_limits<T>::lowest();
        for (Iterator it = begin; it != end; ++it) {
            Eigen::Vector<T, DIM> point = *it;
            for (int i = 0; i < DIM; ++i) {
                min_dim(i) = min_dim(i) < point(i) ? min_dim(i) : point(i);
                max_dim(i) = max_dim(i) > point(i) ? max_dim(i) : point(i);
            }
        }
        T radius = 0;
        for (int i = 0; i < DIM; ++i) {
            radius = radius > (max_dim - min_dim)(i) ? radius : (max_dim - min_dim)(i);
        }
        Sphere<T, DIM>::radius_ = radius;
        Sphere<T, DIM>::center_ = (max_dim + min_dim) / 2;
    }
    template <typename Iterator, typename ValueFunc> void buildBound(Iterator begin, Iterator end, ValueFunc func) {
        Eigen::Vector<T, DIM> min_dim = Eigen::Vector<T, DIM>::Ones() * std::numeric_limits<T>::max();
        Eigen::Vector<T, DIM> max_dim = Eigen::Vector<T, DIM>::Ones() * std::numeric_limits<T>::lowest();
        for (Iterator it = begin; it != end; ++it) {
            Eigen::Vector<T, DIM> point = func(it);
            for (int i = 0; i < DIM; ++i) {
                min_dim(i) = min_dim(i) < point(i) ? min_dim(i) : point(i);
                max_dim(i) = max_dim(i) > point(i) ? max_dim(i) : point(i);
            }
        }
        T radius = 0;
        for (int i = 0; i < DIM; ++i) {
            radius = radius > (max_dim - min_dim)(i) ? radius : (max_dim - min_dim)(i);
        }
        Sphere<T, DIM>::radius_ = radius;
        Sphere<T, DIM>::center_ = (max_dim + min_dim) / 2;
    }

    bool valid() const { return !(Sphere<T, DIM>::radius_ < 0); }

    void Union(const SphereBound &sbb) {
        if (!sbb.valid())
            return;
        if (!valid()) {
            // not initialized
            *this = sbb;
        } else {
            Eigen::Vector<T, DIM> dir = sbb.center() - Sphere<T, DIM>::center_;
            T dist = dir.norm();
            if ((dist + sbb.radius()) > Sphere<T, DIM>::radius_) {
                T old_radius = Sphere<T, DIM>::radius_;
                Sphere<T, DIM>::radius_ = (old_radius + sbb.radius() + dist) / 2;
                Sphere<T, DIM>::center_ += (Sphere<T, DIM>::radius_ - old_radius) * dir.normalized();
            }
        }
    }
    void Union(const Eigen::Vector<T, DIM> &point) {
        if (Sphere<T, DIM>::radius_ < 0) {
            // not initialized
            Sphere<T, DIM>::center_ = point;
            Sphere<T, DIM>::radius_ = 0;
        } else {
            Eigen::Vector<T, DIM> dir = point - Sphere<T, DIM>::center_;
            T dist = dir.norm();
            if (dist > Sphere<T, DIM>::radius_) {
                Sphere<T, DIM>::radius_ = (Sphere<T, DIM>::radius_ + dist) / 2;
                Sphere<T, DIM>::center_ = point - Sphere<T, DIM>::radius_ * dir.normalized();
            }
        }
    }
    bool inBound(const Eigen::Vector<T, DIM> &point, T tolerance = 1e-6) const {
        return Sphere<T, DIM>::contain(point, tolerance);
    }
    RayIntersection<T> rayIntersection(const Ray<T, DIM> &ray) const {
        if (inBound(ray.position())) {
            return RayIntersection<T>{true, 0};
        }
        Eigen::Vector<T, DIM> center_to_pos = Sphere<T, DIM>::center_ - ray.position();
        T projection_len = center_to_pos.dot(ray.direction());
        T dist_square = center_to_pos.squaredNorm() - projection_len * projection_len;
        if (dist_square < Sphere<T, DIM>::radius_ * Sphere<T, DIM>::radius_) {
            // Line hits sphere at t = projection_len ± sqrt(r^2 - dist_square). Use entry (smaller t).
            T t = projection_len - std::sqrt(Sphere<T, DIM>::radius_ * Sphere<T, DIM>::radius_ - dist_square);
            // t < 0 when the ray points away from the sphere: the line hits the sphere behind the origin,
            // so the ray (half-line t >= 0) does not hit. Only report hit when intersection is in front.
            if (t >= 0) {
                return RayIntersection<T>{true, t};
            }
        }
        return RayIntersection<T>{false, 0};
    }
    bool boundIntersection(const SphereBound<T, DIM> &bound) const {
        return (Sphere<T, DIM>::center_ - bound.center()).squaredNorm() <=
               (Sphere<T, DIM>::radius_ + bound.radius()) * (Sphere<T, DIM>::radius_ + bound.radius());
    }
    bool boundIntersection(const AxisAlignedBound<T, DIM> &bound) const { return bound.boundIntersection(*this); }
    template <typename DT> SphereBound<DT, DIM> cast() const {
        return SphereBound<DT, DIM>(static_cast<DT>(Sphere<T, DIM>::radius_),
                                    Sphere<T, DIM>::center_.template cast<DT>().eval());
    }
};

template <typename T, int DIM>
bool AxisAlignedBound<T, DIM>::boundIntersection(const SphereBound<T, DIM> &bound) const {
    Eigen::Vector<T, DIM> nearest = bound.center().cwiseMax(min_vertex).cwiseMin(max_vertex);
    return (nearest - bound.center()).squaredNorm() <= bound.radius() * bound.radius();
}

// template <typename T, int DIM> using Bounds = BoundSet<T, DIM, AxisAlignedBound<T, DIM>, SphereBound<T, DIM>>;
template <typename T, int DIM> using Bounds = BoundSet<T, DIM>;
template <typename T> using Bounds3 = Bounds<T, 3>;
template <typename T> using Bounds2 = Bounds<T, 2>;
using Bounds2f = Bounds2<float>;
using Bounds2d = Bounds2<double>;

using Bounds3f = Bounds3<float>;
using Bounds3d = Bounds3<double>;

template <typename T> using AxisAlignedBound3 = AxisAlignedBound<T, 3>;
template <typename T> using AxisAlignedBound2 = AxisAlignedBound<T, 2>;
using AxisAlignedBound2f = AxisAlignedBound2<float>;
using AxisAlignedBound2d = AxisAlignedBound2<double>;

using AxisAlignedBound3f = AxisAlignedBound3<float>;
using AxisAlignedBound3d = AxisAlignedBound3<double>;

template <typename T> using SphereBound3 = SphereBound<T, 3>;
template <typename T> using SphereBound2 = SphereBound<T, 2>;
using SphereBound2f = SphereBound2<float>;
using SphereBound2d = SphereBound2<double>;

using SphereBound3f = SphereBound3<float>;
using SphereBound3d = SphereBound3<double>;

} // namespace geometry
} // namespace vernon

#endif
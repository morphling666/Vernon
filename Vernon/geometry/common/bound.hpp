#ifndef VERNON_BOUND_H
#define VERNON_BOUND_H

#include "box.hpp"
#include "sphere.hpp"

#include <eigen3/Eigen/Eigen>
#include <typeindex>
#include <variant>
#include <vector>

namespace Vernon {
namespace Geometry {

template <typename T, int DIM> class AxisAlignedBound;
template <typename T, int DIM> class SphereBound;

/// \brief bound set for storing aabb, sbb,..., each type can only exist zero or one object in set
template <typename T, int DIM, typename... BoundTypes> class BoundSet {
public:
    void Union(const BoundSet &bound) { (Union<BoundTypes>(bound.getBound<BoundTypes>()), ...); }
    template <typename BoundT> void Union(const BoundT &bound) {
        BoundT *b1 = getBound<BoundT>();
        if (!b1) {
            emplaceBound<BoundT>(bound);
        } else {
            b1->Union(bound);
        }
    }
    template <typename BoundT, typename... Args> void emplaceBound(Args &&...args) {
        auto it = type_to_offset.find(std::type_index(typeid(BoundT)));
        if (it != type_to_offset.end()) {
            bounds[it->second] = BoundT(std::forward<Args>(args)...);
        } else {
            bounds.emplace_back(std::in_place_type<BoundT>, std::forward<Args>(args)...);
            type_to_offset[std::type_index(typeid(BoundT))] = bounds.size() - 1;
        }
    }
    template <typename BoundT> const BoundT *getBound() const {
        auto it = type_to_offset.find(std::type_index(typeid(BoundT)));
        if (it != type_to_offset.end()) {
            return &std::get<BoundT>(bounds[it->second]);
        }
        return nullptr;
    }
    template <typename BoundT> BoundT *getBound() {
        auto it = type_to_offset.find(std::type_index(typeid(BoundT)));
        if (it != type_to_offset.end()) {
            return &std::get<BoundT>(bounds[it->second]);
        }
        return nullptr;
    }
    template <typename BoundT> RayIntersection<T> rayIntersection(const Ray<T, DIM> &ray) const {
        if (auto bound = getBound<BoundT>()) {
            return bound->rayIntersection(ray);
        }
        // BoundT not exist, return not hit
        return RayIntersection<T>{false, 0};
    }

protected:
    template <typename BoundT> void Union(const BoundT *bound) {
        if (bound)
            Union(*bound);
    }
    std::vector<std::variant<BoundTypes...>> bounds;
    std::unordered_map<std::type_index, size_t> type_to_offset;
};

template <typename T, int DIM> class AxisAlignedBound : public Box<T, DIM> {
public:
    AxisAlignedBound() : Box<T, DIM>(Eigen::Vector<T, DIM>::Zero(), Eigen::Vector<T, DIM>::Zero()) {
        min_vertex = std::numeric_limits<T>::max() * Eigen::Vector<T, DIM>::Ones();
        max_vertex = std::numeric_limits<T>::lowest() * Eigen::Vector<T, DIM>::Ones();
    }
    AxisAlignedBound(Eigen::Vector<T, DIM> min_v, Eigen::Vector<T, DIM> max_v)
        : Box<T, DIM>(max_v - min_v, (min_v + max_v) / 2), min_vertex(std::move(min_v)), max_vertex(std::move(max_v)) {}

    bool valid() const {
        for (int i = 0; i < DIM; ++i)
            if (max_vertex(i) < min_vertex(i))
                return false;
        return true;
    }
    T length(int dim) const { return Box<T, DIM>::_size(dim); }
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
        Box<T, DIM>::_center = (min_vertex + max_vertex) / 2;
        Box<T, DIM>::_size = max_vertex - min_vertex;
    }
    void Union(const Eigen::Vector<T, DIM> &point) {
        for (int i = 0; i < DIM; ++i) {
            min_vertex(i) = minVertex()(i) < point(i) ? minVertex()(i) : point(i);
            max_vertex(i) = maxVertex()(i) > point(i) ? maxVertex()(i) : point(i);
        }
        Box<T, DIM>::_center = (min_vertex + max_vertex) / 2;
        Box<T, DIM>::_size = max_vertex - min_vertex;
    }

    /// \brief normalize a point relative to aabb, min_v will be 0-vector, max_v will be 1-vector
    Eigen::Vector<T, DIM> normalization(const Eigen::Vector<T, DIM> &point) {
        Eigen::Vector<T, DIM> offset = point - min_vertex;
        T epsilon = 1e-8;
        for (int i = 0; i < DIM; ++i)
            offset(i) /= (max_vertex(i) - min_vertex(i) + epsilon);
        return offset;
    }
    bool inBound(const Eigen::Vector<T, DIM> &point) const { return Box<T, DIM>::contain(point); }
    RayIntersection<T> rayIntersection(const Ray<T, DIM> &ray) const {
        T lowt = 0;
        T t;
        bool hit = false;
        Eigen::Vector<T, DIM> hitpoint;

        if (inBound(ray.position)) {
            return RayIntersection<T>{true, 0};
        }
        for (int i = 0; i < DIM; ++i) {
            if (ray.position(i) <= min_vertex(i) && ray.direction(i) > 0) {
                t = (min_vertex(i) - ray.position(i)) / ray.direction(i);
                if (t >= 0) {
                    // Substitute t back into ray and check bounds and dist
                    hitpoint = ray.position + ray.direction * t;
                    if (inBound(hitpoint) && (!hit || t < lowt)) {
                        hit = true;
                        lowt = t;
                    }
                }
            }
            if (ray.position(i) >= max_vertex(i) && ray.direction(i) < 0) {
                t = (max_vertex(i) - ray.position(i)) / ray.direction(i);
                if (t >= 0) {
                    // Substitute t back into ray and check bounds and dist
                    hitpoint = ray.position + ray.direction * t;
                    if (inBound(hitpoint) && (!hit || t < lowt)) {
                        hit = true;
                        lowt = t;
                    }
                }
            }
        }
        return RayIntersection<T>{hit, lowt};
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
        return AxisAlignedBound<DT, DIM>(Box<T, DIM>::_center.template cast<DT>(),
                                         Box<T, DIM>::_size.template cast<DT>());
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

    bool valid() const { return !(Sphere<T, DIM>::_radius < 0); }

    void Union(const SphereBound &sbb) {
        if (!sbb.valid())
            return;
        if (Sphere<T, DIM>::_radius < 0) {
            // not initialized
            *this = sbb;
        } else {
            Eigen::Vector<T, DIM> dir = sbb.center() - Sphere<T, DIM>::_center;
            T dist = dir.norm();
            if ((dist + sbb.radius()) > Sphere<T, DIM>::_radius) {
                T old_radius = Sphere<T, DIM>::_radius;
                Sphere<T, DIM>::_radius = (old_radius + sbb.radius() + dist) / 2;
                Sphere<T, DIM>::_center += (Sphere<T, DIM>::_radius - old_radius) * dir.normalized();
            }
        }
    }
    void Union(const Eigen::Vector<T, DIM> &point) {
        if (Sphere<T, DIM>::_radius < 0) {
            // not initialized
            Sphere<T, DIM>::_center = point;
            Sphere<T, DIM>::_radius = 0;
        } else {
            Eigen::Vector<T, DIM> dir = point - Sphere<T, DIM>::_center;
            T dist = dir.norm();
            if (dist > Sphere<T, DIM>::_radius) {
                Sphere<T, DIM>::_radius = (Sphere<T, DIM>::_radius + dist) / 2;
                Sphere<T, DIM>::_center = point - Sphere<T, DIM>::_radius * dir.normalized();
            }
        }
    }
    bool inBound(const Eigen::Vector<T, DIM> &point) const { return Sphere<T, DIM>::contain(point); }
    RayIntersection<T> rayIntersection(const Ray<T, DIM> &ray) const {
        if (inBound(ray.position)) {
            return RayIntersection<T>{true, 0};
        }
        Eigen::Vector<T, DIM> center_to_pos = Sphere<T, DIM>::_center - ray.position;
        T projection_len = center_to_pos.dot(ray.direction);
        T dist_square = center_to_pos.squaredNorm() - projection_len * projection_len;
        if (dist_square < Sphere<T, DIM>::_radius * Sphere<T, DIM>::_radius) {
            T t = projection_len - std::sqrt(Sphere<T, DIM>::_radius * Sphere<T, DIM>::_radius - dist_square);
            return RayIntersection<T>{true, t};
        }
        return RayIntersection<T>{false, 0};
    }
    bool boundIntersection(const SphereBound<T, DIM> &bound) const {
        return (Sphere<T, DIM>::_center - bound.center()).squaredNorm() <=
               (Sphere<T, DIM>::_radius + bound.radius()) * (Sphere<T, DIM>::_radius + bound.radius());
    }
    bool boundIntersection(const AxisAlignedBound<T, DIM> &bound) const { return bound.boundIntersection(*this); }
    template <typename DT> SphereBound<DT, DIM> cast() const {
        return SphereBound<DT, DIM>(static_cast<DT>(Sphere<T, DIM>::_radius),
                                    Sphere<T, DIM>::_center.template cast<DT>());
    }
};

template <typename T, int DIM>
bool AxisAlignedBound<T, DIM>::boundIntersection(const SphereBound<T, DIM> &bound) const {
    Eigen::Vector<T, DIM> nearest = bound.center().cwiseMax(min_vertex).cwiseMin(max_vertex);
    return (nearest - bound.center()).squaredNorm() <= bound.radius() * bound.radius();
}

template <typename T, int DIM> using Bounds = BoundSet<T, DIM, AxisAlignedBound<T, DIM>, SphereBound<T, DIM>>;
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

} // namespace Geometry
} // namespace Vernon

#endif
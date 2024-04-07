#ifndef BOUNDBOX_H
#define BOUNDBOX_H

#include "macro.h"
#include <eigen3/Eigen/Eigen>
#include <iostream>
#include <limits>
#include <unordered_map>

namespace Vernon {
namespace Geometry {

enum ColliderType { AXIS_ALIGNED_BOX, SPHERE_BOX, OBB, CAPSULE, CONVEX_HULL, COLLIDER_GROUP };

template <typename T, int DIM = 2> struct Ray {
    Ray() : position(Eigen::Vector<T, DIM>::Zero()), direction(Eigen::Vector<T, DIM>::Ones().normalized()) {}
    Ray(const Eigen::Vector<T, DIM> &pos, const Eigen::Vector<T, DIM> &dir)
        : position(pos), direction(dir.normalized()) {}
    inline Eigen::Vector<T, DIM> getHitPos(T t) const { return position + t * direction; }
    Eigen::Vector<T, DIM> position;
    Eigen::Vector<T, DIM> direction;
};

using Ray2i = Ray<int, 2>;
using Ray2f = Ray<float, 2>;
using Ray2d = Ray<double, 2>;

using Ray3i = Ray<int, 3>;
using Ray3f = Ray<float, 3>;
using Ray3d = Ray<double, 3>;

enum IntersectionType {
    BASIC_INTERSECTION,
    OBJECT_INTERSECTION,
    CURVE_INTERSECTION,
    MESHFACE_INTERSECTION,
    MESHEDGE_INTERSECTION,
    MESHVERTEX_INTERSECTION
};
struct Intersection {
    Intersection() : is_hit(false), t(std::numeric_limits<float>::max()), type(BASIC_INTERSECTION) {}
    Intersection(bool hit_, float step) : is_hit(hit_), t(step), type(BASIC_INTERSECTION) {}
    bool is_hit;
    float t;
    IntersectionType type;
};

template <typename T, int DIM> struct CollisionResult {
    bool collide = false;
    T distance = 0;
    Eigen::Vector<T, DIM> witness_a = Eigen::Vector<T, DIM>::Zero();
    Eigen::Vector<T, DIM> witness_b = Eigen::Vector<T, DIM>::Zero();
};

using CollisionResult2f = CollisionResult<float, 2>;
using CollisionResult2d = CollisionResult<double, 2>;
using CollisionResult3f = CollisionResult<float, 3>;
using CollisionResult3d = CollisionResult<double, 3>;

template <typename T, int DIM> class Collider {
public:
    virtual Intersection intersection(const Ray<T, DIM> &ray) { return Intersection{}; }
    // virtual CollisionResult<T, DIM> collide(Collider &cld) = 0;
    ColliderType colliderType() const { collider_type; }
    const Eigen::Vector<T, DIM> &center() const { return _center; }
    Eigen::Vector<T, DIM> &center() { return _center; }
    virtual std::shared_ptr<Collider<T, DIM>> clone() const { return std::make_shared<Collider<T, DIM>>(*this); }
    virtual ~Collider() {}

protected:
    ColliderType collider_type;
    Eigen::Vector<T, DIM> _center;
};

using Collider2f = Collider<float, 2>;
using Collider2d = Collider<double, 2>;

using Collider3f = Collider<float, 3>;
using Collider3d = Collider<double, 3>;

template <typename T, int DIM> class ColliderGroup : public Collider<T, DIM> {
public:
    ColliderGroup() { Collider<T, DIM>::collider_type = COLLIDER_GROUP; }
    void appendCollider(const std::shared_ptr<Collider<T, DIM>> &cld) {
        _colliders.emplace_back(cld);
        Collider<T, DIM>::_center.setZero();
        for (auto &cld : _colliders) {
            Collider<T, DIM>::_center += cld->center();
        }
        Collider<T, DIM>::_center /= _colliders.size();
    }
    Intersection intersection(const Ray<T, DIM> &ray) override {
        Intersection res;
        for (auto &cld : _colliders) {
            Intersection tmp = cld->intersection(ray);
            if (tmp.is_hit && tmp.t < res.t) {
                res.is_hit = true;
                res.t = tmp.t;
            }
        }
        return res;
    }
    ColliderType colliderType() const { return Collider<T, DIM>::collider_type; }
    std::vector<std::shared_ptr<Collider<T, DIM>>> &colliders() { return _colliders; }
    std::shared_ptr<Collider<T, DIM>> clone() const override { return std::make_shared<ColliderGroup<T, DIM>>(*this); }
    ~ColliderGroup() {}

protected:
    std::vector<std::shared_ptr<Collider<T, DIM>>> _colliders;
};

using ColliderGroup2f = ColliderGroup<float, 2>;
using ColliderGroup2d = ColliderGroup<double, 2>;
using ColliderGroup3f = ColliderGroup<float, 3>;
using ColliderGroup3d = ColliderGroup<double, 3>;

using RayIntersectFunction = std::function<void(const Ray3f &, Intersection &)>;

template <typename T, int DIM> class BoundBox : public Collider<T, DIM> {
public:
    BoundBox() {
        Collider<T, DIM>::collider_type = AXIS_ALIGNED_BOX;
        for (int i = 0; i < DIM; ++i) {
            min_vertex(i) = std::numeric_limits<T>::max();
            max_vertex(i) = std::numeric_limits<T>::lowest();
        }
        Collider<T, DIM>::_center.setZero();
        is_init = false;
    }
    BoundBox(const Eigen::Vector<T, DIM> &min_v, const Eigen::Vector<T, DIM> &max_v) {
        Collider<T, DIM>::collider_type = AXIS_ALIGNED_BOX;
        min_vertex = min_v;
        max_vertex = max_v;
        Collider<T, DIM>::_center = (min_vertex + max_vertex) / 2;
        is_init = true;
    }
    template <typename Iterator, typename ValueFunc> BoundBox(Iterator begin, Iterator end, ValueFunc func) {
        Collider<T, DIM>::collider_type = AXIS_ALIGNED_BOX;
        buildBox(begin, end, func);
    }
    template <typename Iterator> BoundBox(Iterator begin, Iterator end) {
        Collider<T, DIM>::collider_type = AXIS_ALIGNED_BOX;
        buildBox(begin, end);
    }
    template <typename Iterator, typename ValueFunc> void buildBox(Iterator begin, Iterator end, ValueFunc func) {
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
        is_init = true;
    }
    template <typename Iterator> void buildBox(Iterator begin, Iterator end) {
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
        is_init = true;
    }
    void buildBox(const Eigen::Vector<T, DIM> &min_v, const Eigen::Vector<T, DIM> &max_v) {
        min_vertex = min_v;
        max_vertex = max_v;
        Collider<T, DIM>::_center = (min_vertex + max_vertex) / 2;
        is_init = true;
    }
    std::shared_ptr<Collider<T, DIM>> clone() const override { return std::make_shared<BoundBox<T, DIM>>(*this); }
    T length(int dim) { return max_vertex(dim) - min_vertex(dim); }
    int longestDim() {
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
    virtual void Union(BoundBox &box) {
        if (is_init == false) {
            min_vertex = box.min_vertex;
            max_vertex = box.max_vertex;
            Collider<T, DIM>::_center = box._center;
            is_init = true;
            return;
        }
        for (int i = 0; i < DIM; ++i) {
            min_vertex(i) = min_vertex(i) < box.min_vertex(i) ? min_vertex(i) : box.min_vertex(i);
            max_vertex(i) = max_vertex(i) > box.max_vertex(i) ? max_vertex(i) : box.max_vertex(i);
        }
        Collider<T, DIM>::_center = (min_vertex + max_vertex) / 2.0f;
    }
    virtual void Union(const Eigen::Vector<T, DIM> &point) {
        if (is_init == false) {
            min_vertex = point;
            max_vertex = point;
            Collider<T, DIM>::_center = point;
            is_init = true;
            return;
        }
        for (int i = 0; i < DIM; ++i) {
            min_vertex(i) = min_vertex(i) < point(i) ? min_vertex(i) : point(i);
            max_vertex(i) = max_vertex(i) > point(i) ? max_vertex(i) : point(i);
        }
        Collider<T, DIM>::_center = (min_vertex + max_vertex) / 2.0f;
    }
    virtual T surfaceArea() {
        T area = 1;
        if (!is_init)
            return 0;
        if constexpr (DIM == 2) {
            for (int i = 0; i < DIM; ++i)
                area *= length(i);
        } else if constexpr (DIM == 3) {
            area = (length(0) * length(1) + length(1) * length(2) + length(2) * length(0)) * 2;
        }
        return area;
    }
    Eigen::Vector<T, DIM> normalization(const Eigen::Vector<T, DIM> &point) {
        Eigen::Vector<T, DIM> offset = point - min_vertex;
        T epsilon = 1e-8;
        for (int i = 0; i < DIM; ++i)
            offset(i) /= (max_vertex(i) - min_vertex(i) + epsilon);
        return offset;
    }
    virtual bool isInBox(const Eigen::Vector<T, DIM> &point) {
        T epsilon = 1e-4;
        for (int i = 0; i < DIM; ++i) {
            if (point(i) - min_vertex(i) > (length(i) + epsilon))
                return false;
        }
        return true;
    }
    Intersection intersection(const Ray<T, DIM> &ray) override {
        float lowt = 0.0f;
        float t;
        bool hit = false;
        Eigen::Vector<T, DIM> hitpoint;

        if (isInBox(ray.position)) {
            return Intersection{true, 0};
        }
        for (int i = 0; i < DIM; ++i) {
            if (ray.position(i) <= min_vertex(i) && ray.direction(i) > 0) {
                t = (min_vertex(i) - ray.position(i)) / ray.direction(i);
                if (t >= 0) {
                    // Substitute t back into ray and check bounds and dist
                    hitpoint = ray.position + ray.direction * t;
                    if (isInBox(hitpoint) && (!hit || t < lowt)) {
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
                    if (isInBox(hitpoint) && (!hit || t < lowt)) {
                        hit = true;
                        lowt = t;
                    }
                }
            }
        }
        return Intersection{hit, lowt};
    }
    Eigen::Vector<T, DIM> minVertex() const { return min_vertex; }
    Eigen::Vector<T, DIM> maxVertex() const { return max_vertex; }
    Eigen::Vector<T, DIM> &minVertex() { return min_vertex; }
    Eigen::Vector<T, DIM> &maxVertex() { return max_vertex; }
    ~BoundBox() {}

protected:
    bool is_init;
    Eigen::Vector<T, DIM> min_vertex;
    Eigen::Vector<T, DIM> max_vertex;
};

template <typename T, int DIM> class SphereBoundBox : public BoundBox<T, DIM> {
public:
    SphereBoundBox() {
        BoundBox<T, DIM>::collider_type = SPHERE_BOX;
        BoundBox<T, DIM>::is_init = false;
    }
    template <typename Iterator> SphereBoundBox(Iterator begin, Iterator end) {
        BoundBox<T, DIM>::collider_type = SPHERE_BOX;
        buildBox(begin, end);
    }
    template <typename Iterator, typename ValueFunc> SphereBoundBox(Iterator begin, Iterator end, ValueFunc func) {
        BoundBox<T, DIM>::collider_type = SPHERE_BOX;
        buildBox(begin, end, func);
    }
    template <typename Iterator> void buildBox(Iterator begin, Iterator end) {
        std::vector<T> min_dim(DIM, std::numeric_limits<T>::max());
        std::vector<T> max_dim(DIM, std::numeric_limits<T>::lowest());
        for (Iterator it = begin; it != end; ++it) {
            Eigen::Vector<T, DIM> point = *it;
            for (int i = 0; i < DIM; ++i) {
                min_dim[i] = min_dim[i] < point(i) ? min_dim[i] : point(i);
                max_dim[i] = max_dim[i] > point(i) ? max_dim[i] : point(i);
            }
        }
        radius_ = 0;
        for (int i = 0; i < DIM; ++i) {
            BoundBox<T, DIM>::min_vertex(i) = min_dim[i];
            BoundBox<T, DIM>::max_vertex(i) = max_dim[i];
            radius_ = radius_ > BoundBox<T, DIM>::length(i) ? radius_ : BoundBox<T, DIM>::length(i);
        }
        BoundBox<T, DIM>::is_init = true;
    }
    template <typename Iterator, typename ValueFunc> void buildBox(Iterator begin, Iterator end, ValueFunc func) {
        std::vector<T> min_dim(DIM, std::numeric_limits<T>::max());
        std::vector<T> max_dim(DIM, std::numeric_limits<T>::lowest());
        for (Iterator it = begin; it != end; ++it) {
            Eigen::Vector<T, DIM> point = func(it);
            for (int i = 0; i < DIM; ++i) {
                min_dim[i] = min_dim[i] < point(i) ? min_dim[i] : point(i);
                max_dim[i] = max_dim[i] > point(i) ? max_dim[i] : point(i);
            }
        }
        radius_ = 0;
        for (int i = 0; i < DIM; ++i) {
            BoundBox<T, DIM>::min_vertex(i) = min_dim[i];
            BoundBox<T, DIM>::max_vertex(i) = max_dim[i];
            radius_ = radius_ > BoundBox<T, DIM>::length(i) ? radius_ : BoundBox<T, DIM>::length(i);
        }
        BoundBox<T, DIM>::is_init = true;
    }
    std::shared_ptr<Collider<T, DIM>> clone() const override { return std::make_shared<SphereBoundBox<T, DIM>>(*this); }
    void Union(BoundBox<T, DIM> &box) override {
        BoundBox<T, DIM>::Union(box);
        T diameter = 0;
        for (int i = 0; i < DIM; ++i) {
            if (BoundBox<T, DIM>::length(i) > diameter)
                diameter = BoundBox<T, DIM>::length(i);
        }
        radius_ = diameter / 2;
        BoundBox<T, DIM>::collider_type = SPHERE_BOX;
    }
    float surfaceArea() override { return M_PI * radius_ * radius_; }
    bool isInBox(const Eigen::Vector<T, DIM> &point) override {
        if ((point - BoundBox<T, DIM>::_center).norm() > radius_)
            return false;
        return true;
    }
    Intersection intersection(const Ray<T, DIM> &ray) override {
        if (isInBox(ray.position)) {
            return Intersection{true, 0};
        }
        Eigen::Vector<T, DIM> centroid_to_pos = BoundBox<T, DIM>::_center - ray.position;
        T projection_len = centroid_to_pos.dot(ray.direction);
        T dist_square = centroid_to_pos.squaredNorm() - projection_len * projection_len;
        if (dist_square < radius_ * radius_) {
            float t = projection_len - std::sqrt(radius_ * radius_ - dist_square);
            return Intersection{true, t};
        }
        return Intersection{false, 0};
    }
    T radius() const { return radius_; }
    T &radius() { return radius_; }
    ~SphereBoundBox() {}

private:
    T radius_;
};

template <typename T> using BoundBox3 = BoundBox<T, 3>;

using BoundBox2i = BoundBox<int, 2>;
using BoundBox2f = BoundBox<float, 2>;
using BoundBox2d = BoundBox<double, 2>;

using BoundBox3i = BoundBox<int, 3>;
using BoundBox3f = BoundBox<float, 3>;
using BoundBox3d = BoundBox<double, 3>;

using SphereBoundBox2i = SphereBoundBox<int, 2>;
using SphereBoundBox2f = SphereBoundBox<float, 2>;
using SphereBoundBox2d = SphereBoundBox<double, 2>;

using SphereBoundBox3i = SphereBoundBox<int, 3>;
using SphereBoundBox3f = SphereBoundBox<float, 3>;
using SphereBoundBox3d = SphereBoundBox<double, 3>;

} // namespace Geometry
} // namespace Vernon

#endif

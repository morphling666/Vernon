#ifndef BOUNDBOX_H
#define BOUNDBOX_H

#include "macro.h"
#include <eigen3/Eigen/Eigen>
#include <limits>
#include <unordered_map>
namespace Vernon {
namespace Utils {

enum BoundBoxType { AXIS_ALIGNED_BOX, SPHERE_BOX };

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
    Intersection() : is_hit(false), t(0), type(BASIC_INTERSECTION) {}
    Intersection(bool hit_, float step) : is_hit(hit_), t(step), type(BASIC_INTERSECTION) {}
    bool is_hit;
    float t;
    IntersectionType type;
};

using RayIntersectFunction = std::function<void(const Utils::Ray3f &, Utils::Intersection &)>;
template <typename T, int DIM = 2> class BoundBox {
public:
    BoundBox() {
        box_type = AXIS_ALIGNED_BOX;
        for (int i = 0; i < DIM; ++i) {
            minVertex(i) = std::numeric_limits<T>::max();
            maxVertex(i) = std::numeric_limits<T>::lowest();
        }
        centroid.setZero();
        is_init = false;
    }
    BoundBox(const Eigen::Vector<T, DIM> &min_v, const Eigen::Vector<T, DIM> &max_v) {
        box_type = AXIS_ALIGNED_BOX;
        minVertex = min_v;
        maxVertex = max_v;
        centroid = (minVertex + maxVertex) / 2;
        is_init = true;
    }
    template <typename Iterator, typename ValueFunc> BoundBox(Iterator begin, Iterator end, ValueFunc func) {
        box_type = AXIS_ALIGNED_BOX;
        buildBox(begin, end, func);
    }
    template <typename Iterator> BoundBox(Iterator begin, Iterator end) {
        box_type = AXIS_ALIGNED_BOX;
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
            minVertex(i) = min_dim[i];
            maxVertex(i) = max_dim[i];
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
            minVertex(i) = min_dim[i];
            maxVertex(i) = max_dim[i];
        }
        is_init = true;
    }
    void buildBox(const Eigen::Vector<T, DIM> &min_v, const Eigen::Vector<T, DIM> &max_v) {
        minVertex = min_v;
        maxVertex = max_v;
        centroid = (minVertex + maxVertex) / 2;
        is_init = true;
    }
    T length(int dim) { return maxVertex(dim) - minVertex(dim); }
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
            minVertex = box.minVertex;
            maxVertex = box.maxVertex;
            centroid = box.centroid;
            is_init = true;
            return;
        }
        for (int i = 0; i < DIM; ++i) {
            minVertex(i) = minVertex(i) < box.minVertex(i) ? minVertex(i) : box.minVertex(i);
            maxVertex(i) = maxVertex(i) > box.maxVertex(i) ? maxVertex(i) : box.maxVertex(i);
        }
        centroid = (minVertex + maxVertex) / 2.0f;
    }
    virtual void Union(const Eigen::Vector<T, DIM> &point) {
        if (is_init == false) {
            minVertex = point;
            maxVertex = point;
            centroid = point;
            is_init = true;
            return;
        }
        for (int i = 0; i < DIM; ++i) {
            minVertex(i) = minVertex(i) < point(i) ? minVertex(i) : point(i);
            maxVertex(i) = maxVertex(i) > point(i) ? maxVertex(i) : point(i);
        }
        centroid = (minVertex + maxVertex) / 2.0f;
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
        Eigen::Vector<T, DIM> offset = point - minVertex;
        T epsilon = 1e-8;
        for (int i = 0; i < DIM; ++i)
            offset(i) /= (maxVertex(i) - minVertex(i) + epsilon);
        return offset;
    }
    Eigen::Vector<T, DIM> &getCenter() { return centroid; }
    virtual bool isInBox(const Eigen::Vector<T, DIM> &point) {
        T epsilon = 1e-4;
        for (int i = 0; i < DIM; ++i) {
            if (point(i) - minVertex(i) > (length(i) + epsilon))
                return false;
        }
        return true;
    }
    virtual Intersection intersection(const Ray<T, DIM> &ray) {
        float lowt = 0.0f;
        float t;
        bool hit = false;
        Eigen::Vector<T, DIM> hitpoint;

        if (isInBox(ray.position)) {
            return Intersection{true, 0};
        }
        for (int i = 0; i < DIM; ++i) {
            if (ray.position(i) <= minVertex(i) && ray.direction(i) > 0) {
                t = (minVertex(i) - ray.position(i)) / ray.direction(i);
                if (t >= 0) {
                    // Substitute t back into ray and check bounds and dist
                    hitpoint = ray.position + ray.direction * t;
                    if (isInBox(hitpoint) && (!hit || t < lowt)) {
                        hit = true;
                        lowt = t;
                    }
                }
            }
            if (ray.position(i) >= maxVertex(i) && ray.direction(i) < 0) {
                t = (maxVertex(i) - ray.position(i)) / ray.direction(i);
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
    virtual ~BoundBox() {}

    BoundBoxType box_type;
    bool is_init;
    Eigen::Vector<T, DIM> centroid;
    Eigen::Vector<T, DIM> minVertex;
    Eigen::Vector<T, DIM> maxVertex;
};

template <typename T, int DIM = 2> class SphereBoundBox : public BoundBox<T, DIM> {
public:
    SphereBoundBox() {
        BoundBox<T, DIM>::box_type = SPHERE_BOX;
        BoundBox<T, DIM>::is_init = false;
    }
    template <typename Iterator> SphereBoundBox(Iterator begin, Iterator end) {
        BoundBox<T, DIM>::box_type = SPHERE_BOX;
        buildBox(begin, end);
    }
    template <typename Iterator, typename ValueFunc> SphereBoundBox(Iterator begin, Iterator end, ValueFunc func) {
        BoundBox<T, DIM>::box_type = SPHERE_BOX;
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
            BoundBox<T, DIM>::minVertex(i) = min_dim[i];
            BoundBox<T, DIM>::maxVertex(i) = max_dim[i];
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
            BoundBox<T, DIM>::minVertex(i) = min_dim[i];
            BoundBox<T, DIM>::maxVertex(i) = max_dim[i];
            radius_ = radius_ > BoundBox<T, DIM>::length(i) ? radius_ : BoundBox<T, DIM>::length(i);
        }
        BoundBox<T, DIM>::is_init = true;
    }
    void Union(BoundBox<T, DIM> &box) override {
        BoundBox<T, DIM>::Union(box);
        T diameter = 0;
        for (int i = 0; i < DIM; ++i) {
            if (BoundBox<T, DIM>::length(i) > diameter)
                diameter = BoundBox<T, DIM>::length(i);
        }
        radius_ = diameter / 2;
        BoundBox<T, DIM>::box_type = SPHERE_BOX;
    }
    float surfaceArea() override { return M_PI * radius_ * radius_; }
    bool isInBox(const Eigen::Vector<T, DIM> &point) override {
        if ((point - BoundBox<T, DIM>::centroid).norm() > radius_)
            return false;
        return true;
    }
    ~SphereBoundBox() {}
    Intersection intersection(const Ray<T, DIM> &ray) override {
        if (isInBox(ray.position)) {
            return Intersection{true, 0};
        }
        Eigen::Vector<T, DIM> centroid_to_pos = BoundBox<T, DIM>::centroid - ray.position;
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

} // namespace Utils
} // namespace Vernon

#endif

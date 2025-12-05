#ifndef VERNON_CONVEX_HULL_COLLIDER_H
#define VERNON_CONVEX_HULL_COLLIDER_H

#include "convex_hull.hpp"
#include "geometry/algorithm/convex_collision.hpp"
#include "geometry/common/capsule_collider.hpp"

namespace vernon::geometry {

template <typename T, int DIM> class ConvexHullCollider : public ShapeTrait<T, DIM> {
public:
    ConvexHullCollider(std::string name = "") : ShapeTrait<T, DIM>(std::move(name)) {}
    void setTransform(Eigen::Matrix<T, DIM + 1, DIM + 1> &transform) { transform_ = std::move(transform); }

    CollisionResult<T, DIM> collisionDetection(const ConvexHullCollider<T, DIM> &collider) const {
        CollisionResult<T, DIM> result;
        ConvexCollision<DIM> convex_collision(
            [this](const Eigen::Vector<double, DIM> &dir) { return getSupportVertex(dir.template cast<T>()); },
            [&collider](const Eigen::Vector<double, DIM> &dir) {
                return collider.getSupportVertex(dir.template cast<T>());
            });
        auto res = convex_collision.distance();
        return result;
    }
    CollisionResult<T, DIM> collisionDetection(const BoxCollider<T, DIM> &collider) const {
        CollisionResult<T, DIM> result;
        ConvexCollision<DIM> convex_collision(
            [this](const Eigen::Vector<double, DIM> &dir) { return getSupportVertex(dir.template cast<T>()); },
            [&collider](const Eigen::Vector<double, DIM> &dir) {
                return collider.getSupportVertex(dir.template cast<T>());
            });
        auto res = convex_collision.distance();
        return result;
    }
    CollisionResult<T, DIM> collisionDetection(const SphereCollider<T, DIM> &collider) const {
        CollisionResult<T, DIM> result;
        ConvexCollision<DIM> convex_collision(
            [this](const Eigen::Vector<double, DIM> &dir) { return getSupportVertex(dir.template cast<T>()); },
            [&collider](const Eigen::Vector<double, DIM> &dir) {
                return collider.getSupportVertex(dir.template cast<T>());
            });
        auto res = convex_collision.distance();
        return result;
    }
    CollisionResult<T, DIM> collisionDetection(const CapsuleCollider<T, DIM> &collider) const {
        CollisionResult<T, DIM> result;
        ConvexCollision<DIM> convex_collision(
            [this](const Eigen::Vector<double, DIM> &dir) { return getSupportVertex(dir.template cast<T>()); },
            [&collider](const Eigen::Vector<double, DIM> &dir) {
                return collider.getSupportVertex(dir.template cast<T>());
            });
        auto res = convex_collision.distance();
        return result;
    }
    SupportVertex<DIM> getSupportVertex(const Eigen::Vector<T, DIM> &dir) const {
        Eigen::Vector<T, DIM + 1> trans_dir{Eigen::Vector<T, DIM + 1>::Zero()};
        trans_dir.template segment<DIM>(0) = dir;
        SupportVertex<DIM> support_v = convex_hull_.getSupportVertex((transform_ * trans_dir).template segment<DIM>(0));
        Eigen::Vector<T, DIM + 1> trans_pos{Eigen::Vector<T, DIM + 1>::Ones()};
        trans_pos.template segment<DIM>(0) = support_v.pos.template cast<T>();
        support_v.pos = ((transform_ * trans_pos).template segment<DIM>(0)).template cast<double>();
        return support_v;
    }
    Eigen::Vector<T, DIM> center() const { return convex_hull_.center(); }
    void buildBounds() {
        // add aabb bound
    }

private:
    ConvexHull<T, DIM> convex_hull_;
    Eigen::Matrix<T, DIM + 1, DIM + 1> transform_{Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity()};
};

template <typename T, int DIM>
CollisionResult<T, DIM> BoxCollider<T, DIM>::collisionDetection(const ConvexHullCollider<T, DIM> &collider) const {
    CollisionResult<T, DIM> result = collider.collisionDetection(*this);
    std::swap(result.witness_a, result.witness_b);
    if (result.collision()) {
        result.contact->normal = -result.contact->normal;
    }
    return result;
}

template <typename T, int DIM>
CollisionResult<T, DIM> SphereCollider<T, DIM>::collisionDetection(const ConvexHullCollider<T, DIM> &collider) const {
    CollisionResult<T, DIM> result = collider.collisionDetection(*this);
    std::swap(result.witness_a, result.witness_b);
    if (result.collision()) {
        result.contact->normal = -result.contact->normal;
    }
    return result;
}

template <typename T, int DIM>
CollisionResult<T, DIM> CapsuleCollider<T, DIM>::collisionDetection(const ConvexHullCollider<T, DIM> &collider) const {
    CollisionResult<T, DIM> result = collider.collisionDetection(*this);
    std::swap(result.witness_a, result.witness_b);
    if (result.collision()) {
        result.contact->normal = -result.contact->normal;
    }
    return result;
}

template <typename T> using ConvexHullCollider3 = ConvexHullCollider<T, 3>;

using ConvexHullCollider3f = ConvexHullCollider3<float>;
using ConvexHullCollider3d = ConvexHullCollider3<double>;

} // namespace vernon::geometry

#endif
#ifndef VERNON_SCENE_COLLIDER_COMPONENT_H
#define VERNON_SCENE_COLLIDER_COMPONENT_H

#include "geometry/common/collider.hpp"
#include "physics_engine/physics_material.h"
#include "primitive.h"

using namespace vernon::geometry;

namespace vernon {

/// \brief collider component include collider and physics material param
template <typename T, int DIM, typename CldTy> class ColliderComponent : public Primitive<T, DIM> {
public:
    ColliderComponent(std::string name = "") : Primitive<T, DIM>(std::move(name)) {}
    ColliderComponent(const ColliderComponent &comp) { *this = comp; }
    ColliderComponent(ColliderComponent &&comp) noexcept { *this = std::move(comp); }
    ColliderComponent &operator=(const ColliderComponent &comp) {
        Primitive<T, DIM>::operator=(comp);
        if (!comp.collider_) {
            collider_ = nullptr;
        } else {
            collider_ = std::make_shared<CldTy>(*comp.collider_);
        }
        if (!comp.physics_material_param_) {
            physics_material_param_ = nullptr;
        } else {
            physics_material_param_ = std::make_shared<physics::PhysicsMaterialParam>(*comp.physics_material_param_);
        }
        return *this;
    }
    ColliderComponent &operator=(ColliderComponent &&comp) noexcept {
        Primitive<T, DIM>::operator=(std::move(comp));
        if (comp.collider_) {
            collider_ = std::move(comp.collider_);
        }
        if (comp.physics_material_param_) {
            physics_material_param_ = std::move(comp.physics_material_param_);
        }
        return *this;
    }
    void setCollider(const std::shared_ptr<CldTy> &collider) { collider_ = collider; }
    void setPhysicsMaterialParam(const std::shared_ptr<physics::PhysicsMaterialParam> &physics_material_param) {
        physics_material_param_ = physics_material_param;
    }

    std::shared_ptr<CldTy> &getCollider() { return collider_; }

    Eigen::Vector3f center() const override {
        return Primitive<T, DIM>::frame_.mapFromLocalToWorldPosition(collider_->center());
    }

    geometry::SphereBound<T, DIM> getSphereBound() const override {
        auto *sbb = collider_->bound().template get<geometry::SphereBound<T, DIM>>();
        return geometry::SphereBound<T, DIM>(sbb->radius() * Primitive<T, DIM>::frame_.localScale().maxCoeff(),
                                             Primitive<T, DIM>::frame_.mapFromLocalToWorldPosition(sbb->center()));
    }
    geometry::AxisAlignedBound<T, DIM> getAxisAlignedBound() const override {
        // transform vertex and recompute bound
        auto *aabb = collider_->bound().template get<geometry::AxisAlignedBound<T, DIM>>();
        Eigen::Vector<T, DIM> new_max_vert = Primitive<T, DIM>::frame_.mapFromLocalToWorldPosition(aabb->minVertex());
        Eigen::Vector<T, DIM> new_min_vert = Primitive<T, DIM>::frame_.mapFromLocalToWorldPosition(aabb->maxVertex());
        geometry::AxisAlignedBound<T, DIM> new_aabb;
        new_aabb.Union(new_min_vert);
        new_aabb.Union(new_max_vert);
        return new_aabb;
    }

    virtual CldTy getTransformedCollider() const = 0;

    std::shared_ptr<physics::PhysicsMaterialParam> &getPhysicsMaterialParam() { return physics_material_param_; }

    template <typename RightCldTy>
    CollisionResult<T, DIM> collisionDetection(const ColliderComponent<T, DIM, RightCldTy> &collider) const {
        return getTransformedCollider().collisionDetection(collider.getTransformedCollider());
    }

private:
    std::shared_ptr<CldTy> collider_;
    std::shared_ptr<physics::PhysicsMaterialParam> physics_material_param_;
};

template <typename T, int DIM> class BoxColliderComponent;
template <typename T, int DIM> class SphereColliderComponent;
template <typename T, int DIM> class CapsuleColliderComponent;
template <typename T, int DIM> class ConvexHullColliderComponent;

template <typename T, int DIM, bool IsConst> class ColliderRefBase {
    using ColliderPointer = std::conditional_t<
        IsConst,
        std::variant<BoxColliderComponent<T, DIM> *, SphereColliderComponent<T, DIM> *,
                     CapsuleColliderComponent<T, DIM> *, ConvexHullColliderComponent<T, DIM> *>,
        std::variant<const BoxColliderComponent<T, DIM> *, const SphereColliderComponent<T, DIM> *,
                     const CapsuleColliderComponent<T, DIM> *, const ConvexHullColliderComponent<T, DIM> *>>;

public:
    ColliderRefBase() = default;
    ColliderRefBase(const ColliderPointer &collider) : collider_ref_(collider) {}
    ColliderRefBase(const ColliderRefBase<T, DIM, false> &non_const_ref) : collider_ref_(non_const_ref.collider_ref_) {}
    ColliderRefBase &operator=(const ColliderPointer &collider) {
        collider_ref_ = collider;
        return *this;
    }
    ColliderRefBase &operator=(const ColliderRefBase<T, DIM, false> &non_const_ref) {
        collider_ref_ = non_const_ref.collider_ref_;
        return *this;
    }
    CollisionResult<T, DIM> collisionDetection(const ColliderRefBase &cld_ref) const {
        return std::visit(
            [&](auto &&cld1) {
                return std::visit([&](auto &&cld2) { return cld1->collisionDetection(*cld2); }, cld_ref.collider_ref_);
            },
            collider_ref_);
    }

private:
    ColliderPointer collider_ref_;
};

template <typename T, int DIM> using ColliderRef = ColliderRefBase<T, DIM, false>;
template <typename T, int DIM> using ColliderConstRef = ColliderRefBase<T, DIM, true>;

template <typename T, int DIM> struct ColliderPair {
    ColliderConstRef<T, DIM> collider_a;
    ColliderConstRef<T, DIM> collider_b;
};

template <typename T> using ColliderPair3 = ColliderPair<T, 3>;

using ColliderPair3f = ColliderPair3<float>;
using ColliderPair3d = ColliderPair3<double>;

} // namespace vernon

#endif
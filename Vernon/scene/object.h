#ifndef OBJECT_HEADER
#define OBJECT_HEADER

#include "component/capsule_collider.hpp"
#include "component/mesh_component.h"
#include "physics_engine/physics_material.h"

namespace vernon {

enum class BasicObjectType { MeshPlane, MeshCube, MeshSphere, MeshCylinder, MeshCone };

class Coordinator;
class Cube;
class Rotator;

// struct ObjectIntersection : public Intersection {
//     ObjectIntersection() : Intersection() { type = OBJECT_INTERSECTION; }
//     ObjectIntersection(bool hit_, float step) : Intersection(hit_, step) { type = OBJECT_INTERSECTION; }
//     std::string obj_name;
// };

// struct SurfaceObjectRelation : public SurfaceRelation {
//     SurfaceObjectRelation() : SurfaceRelation() { type = OBJECT_RELATION; }
//     std::vector<std::string> obj_name;
// };

class Object : public Primitive3f {
public:
    // declare events
    struct UpdateEvent {};

    // ENABLE_ALL_REFLECTION(Object)
    Object(std::string name = "") : Primitive3f(std::move(name)) {}

    /// \brief add geometry component
    template <typename GeoCompTy, typename... Args> GeoCompTy *addGeometryComponent(Args &&...args) {
        int old_size = geometries_.size();
        auto comp = geometries_.addComponent<GeoCompTy>(std::forward<Args>(args)...);
        // default object will be transform parent of geometry
        comp->setTransformParent(this);
        return comp;
    }

    template <typename CldCompTy, typename... Args> CldCompTy *addColliderComponent(Args &&...args) {
        auto comp = colliders_.addCollider<CldCompTy>(std::forward<Args>(args)...);
        comp->setTransformParent(this);
        return comp;
    }
    template <typename GeoCompTy> void removeGeometryComponent(GeoCompTy *geo_comp) {
        int old_size = geometries_.size();
        geometries_.removeComponent(geo_comp);
    }
    template <typename CldCompTy> void removeCollider(CldCompTy *cld_comp) { colliders_.removeCollider(cld_comp); }

    Eigen::Vector3f center() const override;
    geometry::SphereBound3f getSphereBound() const override;
    geometry::AxisAlignedBound3f getAxisAlignedBound() const override;

    void packIntoGroup(Object *obj, bool transform_parent = true);
    void unpackFromGroup(Object *obj);
    void unpack();

    GeometryComponents &geometries() { return geometries_; }
    ColliderComponents3f &colliders() { return colliders_; }
    std::unordered_set<Object *> &objects() { return objects_; }

    const GeometryComponents &geometries() const { return geometries_; }
    const ColliderComponents3f &colliders() const { return colliders_; }
    const std::unordered_set<Object *> &objects() const { return objects_; }

    void rayIntersection(const geometry::Ray3f &ray, geometry::RayIntersectionf &intersection) const override;
    void regionSelection(geometry::Frustum3f &region, geometry::ShapeRelationResult &relation,
                         std::function<bool(geometry::ShapeRelation)> filter) const override;

    template <typename PM, typename... Args> PM *setPhysicsMaterial(Args &&...args) {
        physics_material_ = std::make_unique<PM>(std::forward<Args>(args)...);
        return dynamic_cast<PM *>(physics_material_.get());
    }
    physics::PhysicsMaterial *physicsMaterial() { return physics_material_.get(); }
    bool collidable() const { return colliders_.size() && collidable_; }
    bool freeze() const { return freeze_; }

    bool &collidable() { return collidable_; }
    bool &freeze() { return freeze_; }

protected:
    /// \brief update object center, bounds
    void update();

    GeometryComponents geometries_;
    ColliderComponents3f colliders_;
    std::unordered_set<Object *> objects_;
    std::unique_ptr<physics::PhysicsMaterial> physics_material_;
    bool collidable_{true};
    bool freeze_{false};
};

} // namespace vernon
#endif

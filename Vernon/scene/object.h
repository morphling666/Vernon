#ifndef OBJECT_HEADER
#define OBJECT_HEADER

#include "geometry/geometry.hpp"
#include "physics_engine/physics_material.h"

namespace Vernon {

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

class Object : public Geometry::Primitive {
public:
    // declare events
    struct UpdateEvent {};

    ENABLE_ALL_REFLECTION(Object)
    Object(std::string name = "") : Geometry::Primitive(std::move(name)) {}

    template <typename GeometryT, typename... Args> GeometryT *addGeometry(Args &&...args) {
        int old_size = _geometries.size();
        auto geo = _geometries.addGeometry<GeometryT>(std::forward<Args>(args)...);
        geo->setTransformParent(this);
        _center = _center * old_size + geo->center() / _geometries.size();
        _bounds.Union(geo->bound());
        /// TODO: should consider geometries transform with model matrix without update true position
        // bind bounds, center update event
        connect<Geometry::VertexUpdate>(geo, this, [this](const Geometry::VertexUpdate &event) { update(); });
        connect<Geometry::TransformUpdate>(geo, this, [this](const Geometry::TransformUpdate &event) { update(); });
        return geo;
    }

    template <typename ColliderT, typename... Args> ColliderT *addCollider(Args &&...args) {
        auto cld = _colliders.addCollider<ColliderT>(std::forward<Args>(args)...);
        cld->setTransformParent(this);
        /// TODO: object may want to use colliders bound as object bound
        return cld;
    }
    template <typename GeometryT> void removeGeometry(GeometryT *geometry) {
        int old_size = _geometries.size();
        _center = _center * old_size - geometry->center() / (old_size - 1);
        _geometries.removeGeometry(geometry);
        /// TODO: update bounds
        update();
    }
    template <typename ColliderT> void removeCollider(ColliderT *cld) { _colliders.removeCollider(cld); }

    Geometry::Geometries &geometries() { return _geometries; }
    Geometry::Colliders3f &colliders() { return _colliders; }
    const Eigen::Vector3f &center() const { return _center; }

    const Geometry::Geometries &geometries() const { return _geometries; }
    const Geometry::Colliders3f &colliders() const { return _colliders; }

    void rayIntersection(const Geometry::Ray3f &ray, Geometry::RayIntersectionf &intersection) const override;
    void regionSelection(Geometry::Frustum3f &region, Geometry::ShapeRelationResult &relation,
                         std::function<bool(Geometry::ShapeRelation)> filter) const override;

    template <typename PM, typename... Args> PM *setPhysicsMaterial(Args &&...args) {
        physics_material = std::make_unique<PM>(std::forward<Args>(args)...);
        return dynamic_cast<PM *>(physics_material.get());
    }
    PhysicsEngine::PhysicsMaterial *physicsMaterial() { return physics_material.get(); }
    bool collidable() const { return _colliders.size() && _collidable; }
    bool freeze() const { return _freeze; }

    bool &collidable() { return _collidable; }
    bool &freeze() { return _freeze; }

protected:
    /// \brief update object center, bounds
    void update();

    Eigen::Vector3f _center;
    Geometry::Geometries _geometries;
    Geometry::Colliders3f _colliders;
    std::unique_ptr<PhysicsEngine::PhysicsMaterial> physics_material;
    bool _collidable{true};
    bool _freeze{false};
};

class ObjectGroup : public Geometry::Primitive {
public:
    // declare events
    struct UpdateEvent {};

    ObjectGroup(std::string name = "") : Geometry::Primitive(std::move(name)) {}
    const std::unordered_set<std::shared_ptr<Object>> &objects() const { return _objects; }
    void packIntoGroup(const std::shared_ptr<Object> &obj, bool transform_parent = true);
    void unpackFromGroup(const std::shared_ptr<Object> &obj);
    void unpack();
    std::vector<const Geometry::Colliders3f *> colliders() const;
    PhysicsEngine::PhysicsMaterial *physicsMaterial() { return physics_material.get(); }
    bool collidable() const { return colliders().size() && _collidable; }
    bool freeze() const { return _freeze; }

    bool &collidable() { return _collidable; }
    bool &freeze() { return _freeze; }

protected:
    void buildBounds();
    std::unordered_set<std::shared_ptr<Object>> _objects;
    std::unique_ptr<PhysicsEngine::PhysicsMaterial> physics_material;
    bool _collidable{true};
    bool _freeze{false};
};

CLASS_REFLECTION(Object)
FIELD_BEGIN(Object)
FIELD(_name, Object, PROPERTY("Hint", "Name"))
// FIELD(_collidable, Object, PROPERTY("Hint", "Colidable"), PROPERTY("Check Box", false))
// FIELD(_freeze, Object, PROPERTY("Hint", "Freeze"), PROPERTY("Check Box", false))
FIELD_END CLASS_REFLECTION_END

// FIELD(transparency, Geometry::Object, PROPERTY("Hint", "Transparency"), PROPERTY("Horizontal Slider", Range(0, 255)))

} // namespace Vernon
#endif

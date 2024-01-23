#ifndef OBJECT_HEADER
#define OBJECT_HEADER

#include "physics_engine/physics_material.h"
#include "primitive.h"
namespace Vernon {

enum CoordinateMode { MOVE_MODE, SCALE_MODE, ROTATE_MODE };

namespace Geometry {

enum BasicObjectType { MeshPlane, MeshCube, MeshSphere, MeshCylinder, MeshCone };
enum SubdivisionType { LOOP_SUBDIVISION, CATNULLCLARK_SUBDIVISION };

class Coordinator;
class Cube;
class Rotator;

struct ObjectIntersection : public Intersection {
    ObjectIntersection() : Intersection() { type = OBJECT_INTERSECTION; }
    ObjectIntersection(bool hit_, float step) : Intersection(hit_, step) { type = OBJECT_INTERSECTION; }
    std::string obj_name;
};

struct SurfaceObjectRelation : public SurfaceRelation {
    SurfaceObjectRelation() : SurfaceRelation() { type = OBJECT_RELATION; }
    std::vector<std::string> obj_name;
};

class Object {
public:
    ENABLE_ALL_REFLECTION(Object)
    Object(const std::shared_ptr<Primitive> &shape = nullptr);
    Object(const std::string &name, const std::shared_ptr<Primitive> &shape = nullptr);
    Object(const Object &obj);
    Object &operator=(const Object &obj);
    virtual void render(Scene *scene);
    std::string &name() { return _name; }
    const std::string &name() const { return _name; }
    bool &colidable() { return _colidable; }
    bool &freeze() { return _freeze; }
    std::shared_ptr<Primitive> &shape() { return _shape; }
    const std::shared_ptr<Primitive> &shape() const { return _shape; }
    std::shared_ptr<Collider3f> &collider() { return _collider; }
    const std::shared_ptr<Collider3f> &collider() const { return _collider; }
    virtual ~Object() {}

protected:
    std::string _name;
    std::shared_ptr<Primitive> _shape;
    std::shared_ptr<PhysicsEngine::PhysicsMaterial> physics_material;
    std::shared_ptr<Collider3f> _collider;
    bool _colidable;
    bool _freeze;
};

} // namespace Geometry

CLASS_REFLECTION(Geometry::Object)
FIELD_BEGIN(Object)
FIELD(_name, Geometry::Object, PROPERTY("Hint", "Name"))
FIELD(_colidable, Geometry::Object, PROPERTY("Hint", "Colidable"), PROPERTY("Check Box", false))
FIELD(_freeze, Geometry::Object, PROPERTY("Hint", "Freeze"), PROPERTY("Check Box", false))
FIELD_END CLASS_REFLECTION_END

// FIELD(transparency, Geometry::Object, PROPERTY("Hint", "Transparency"), PROPERTY("Horizontal Slider", Range(0, 255)))

} // namespace Vernon
#endif

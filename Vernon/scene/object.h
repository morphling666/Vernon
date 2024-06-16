#ifndef OBJECT_HEADER
#define OBJECT_HEADER

#include "geometry/primitive.h"
#include "physics_engine/physics_material.h"
namespace Vernon {

namespace Geometry {

enum BasicObjectType { MeshPlane, MeshCube, MeshSphere, MeshCylinder, MeshCone };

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

class Object : public Primitive {
public:
    ENABLE_ALL_REFLECTION(Object)
    Object(const std::shared_ptr<Primitive> &shape = nullptr);
    Object(const std::string &name, const std::shared_ptr<Primitive> &shape = nullptr);
    virtual void render(Scene *scene);

    bool &colidable() { return _colidable; }
    bool &freeze() { return _freeze; }
    std::shared_ptr<Primitive> shape() const { return _shape; }

protected:
    void rayIntersection(const Ray3f &ray, Intersection &intersection) override;
    void regionSelection(ViewField &region, SurfaceRelation &relation,
                         std::function<bool(SurfaceRelationType)> filter) override;
    void translateWithRefCoord(const Eigen::Vector3f &offset, const Utils::Transformf &ref_coord, int mask) override;
    void rotateWithRefCoord(const Eigen::Matrix3f &rotation, const Utils::Transformf &ref_coord, int mask) override;
    void scaleWithRefCoord(const Eigen::Vector3f &scale_factor, const Utils::Transformf &ref_coord, int mask) override;
    void generalTransformWithRefCoord(const Eigen::Matrix4f &trans, const Utils::Transformf &ref_coord,
                                      int mask) override;
    std::shared_ptr<Primitive> _shape;
    std::shared_ptr<PhysicsEngine::PhysicsMaterial> physics_material;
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

#ifndef OBJECT_HEADER
#define OBJECT_HEADER

#include "primitive.h"

namespace Vernon {

class Scene;

enum CoordinateMode { MOVE_MODE, SCALE_MODE, ROTATE_MODE };

namespace Geometry {

enum ObjectTrait { PARAMATIC_CURVE, PARAMATIC_SURFACE, TRIANGLE_MESH, POLYGON_MESH, VOXEL_MESH };
enum BasicObjectType { MeshPlane, MeshCube, MeshSphere, MeshCylinder, MeshCone };
enum SubdivisionType { LOOP_SUBDIVISION, CATNULLCLARK_SUBDIVISION };

class Coordinator;
class Cube;
class Rotator;

struct ObjectIntersection : public Utils::Intersection {
    ObjectIntersection() : Intersection() { type = Utils::OBJECT_INTERSECTION; }
    ObjectIntersection(bool hit_, float step) : Intersection(hit_, step) { type = Utils::OBJECT_INTERSECTION; }
    std::string obj_name;
};

struct SurfaceObjectRelation : public SurfaceRelation {
    SurfaceObjectRelation() : SurfaceRelation() { type = OBJECT_RELATION; }
    std::vector<std::string> obj_name;
};

class Object : public Primitive {
public:
    ENABLE_ALL_REFLECTION(Object)
    Object(Utils::TransformTreeSystem<Primitive> *sys = nullptr);
    Object(const Object &obj);
    Object &operator=(const Object &obj);
    virtual void renderVertex();
    virtual void renderEdge();
    virtual void renderFace();
    virtual void renderNormal();
    virtual void renderGeodesic();
    virtual void renderSilhouette();
    void render(int renderMode);

    virtual void generateUV();
    virtual void smooth(int level, bool is_global);
    virtual void subdivision(SubdivisionType type, int level);
    virtual void generateLOD(int level);
    void addToScene(Scene *scene);
    // 0 is opaque, 0~1 is transparency
    bool isTransparent() { return _transparency > 1e-6; }
    void change_status(bool colide, bool frez) {
        _colidable = colide;
        _freeze = frez;
    }
    bool &colidable() { return _colidable; }
    bool &freeze() { return _freeze; }
    float &transparency() { return _transparency; }
    virtual ~Object() {}
    ObjectTrait trait;

protected:
    Scene *viewers;
    bool _colidable;
    bool _freeze;
    float _transparency;
};

} // namespace Geometry

CLASS_REFLECTION(Geometry::Object)
INHERIT(BASE_CLASS(Primitive)) FIELD_BEGIN(Object)
    FIELD(colidable, Geometry::Object, PROPERTY("Hint", "Colidable"), PROPERTY("Check Box", false))
        FIELD(freeze, Geometry::Object, PROPERTY("Hint", "Freeze"), PROPERTY("Check Box", false))
            FIELD(transparency, Geometry::Object, PROPERTY("Hint", "Transparency"),
                  PROPERTY("Horizontal Slider", Range(0, 255))) FIELD_END CLASS_REFLECTION_END

} // namespace Vernon
#endif

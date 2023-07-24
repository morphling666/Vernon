#ifndef OBJECT_HEADER
#define OBJECT_HEADER

#include "primitive.h"
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

#define ENABLE_COORD 0x00000001
#define ENABLE_FACE 0x00000002
#define ENABLE_EDGE 0x00000004
#define ENABLE_NORMAL 0x00000008
#define ENABLE_VERTEX 0x00000010
#define ENABLE_GEODESIC 0x00000020

namespace Vernon {

class Scene;

enum ObjectTrait { PARAMATIC_CURVE, PARAMATIC_SURFACE, TRIANGLE_MESH, POLYGON_MESH, VOXEL_MESH };
enum BasicObjectType { MeshPlane, MeshCube, MeshSphere };
enum SubdivisionType { LOOP_SUBDIVISION, CATNULLCLARK_SUBDIVISION };

enum CoordinateMode { MOVE_MODE, SCALE_MODE, ROTATE_MODE };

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
    Object(Primitive *parent_ = nullptr);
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
    void createWidget(QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker = nullptr) override;
    bool is_colidable() { return colidable; }
    bool is_freezed() { return freeze; }
    bool isTransparent() { return transparency > 1e-6; }
    void change_status(bool colide, bool frez) {
        colidable = colide;
        freeze = frez;
    }
    virtual ~Object() {}
    ObjectTrait trait;

protected:
    Scene *viewers;
    bool colidable;
    bool freeze;
    float transparency;
};

CLASS_REFLECTION(Object)
INHERIT(BASE_CLASS(Primitive))
FIELD_BEGIN(Object, "Object")
FIELD(colidable, Object, PROPERTY("Hint", "Colidable"), PROPERTY("Check Box", false))
FIELD(freeze, Object, PROPERTY("Hint", "Freeze"), PROPERTY("Check Box", false))
FIELD(transparency, Object, PROPERTY("Hint", "Transparency"), PROPERTY("Horizontal Slider", Range(0, 255)))
FIELD_END
CLASS_REFLECTION_END

} // namespace Vernon
#endif

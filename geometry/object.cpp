#include "scene.h"

namespace Vernon {
namespace Geometry {
Object::Object(Utils::TransformTreeSystem<Primitive> *sys)
    : Primitive(sys), _colidable(false), _freeze(false), _transparency(0.0) {}

Object::Object(const Object &obj) {
    _name = obj._name;
    trait = obj.trait;
    viewers = obj.viewers;
    aabb = obj.aabb;
    centroid = obj.centroid;
    transform = obj.transform;
    _colidable = obj._colidable;
    _freeze = obj._freeze;
    _transparency = obj._transparency;
    system = obj.system;
}

Object &Object::operator=(const Object &obj) {
    _name = obj._name;
    trait = obj.trait;
    viewers = obj.viewers;
    aabb = obj.aabb;
    centroid = obj.centroid;
    transform = obj.transform;
    _colidable = obj._colidable;
    _freeze = obj._freeze;
    system = obj.system;
    _transparency = obj._transparency;
    return *this;
}

void Object::renderVertex() {}

void Object::renderEdge() {}

void Object::renderFace() {}

void Object::renderNormal() {}

void Object::renderGeodesic() {}

void Object::renderSilhouette() {}

void Object::render(int renderMode) {
    if (renderMode & ENABLE_VERTEX)
        renderVertex();
    if (renderMode & ENABLE_EDGE)
        renderEdge();
    if (renderMode & ENABLE_FACE)
        renderFace();
    if (renderMode & ENABLE_NORMAL)
        renderNormal();
    if (renderMode & ENABLE_GEODESIC)
        renderGeodesic();
}

void Object::generateUV() {}

void Object::smooth(int level, bool is_global) {}

void Object::subdivision(SubdivisionType type, int level) {}

void Object::generateLOD(int level) {}

void Object::addToScene(Scene *scene) { viewers = scene; }

} // namespace Geometry
} // namespace Vernon

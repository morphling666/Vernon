#include "object.h"

namespace Vernon {
namespace Geometry {
Object::Object(Utils::TransformTreeSystem<Primitive> *sys)
    : Primitive(sys), _colidable(false), _freeze(false), _transparency(0.0) {}

Object::Object(const Object &obj) {
    _name = obj._name;
    trait = obj.trait;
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
    aabb = obj.aabb;
    centroid = obj.centroid;
    transform = obj.transform;
    _colidable = obj._colidable;
    _freeze = obj._freeze;
    system = obj.system;
    _transparency = obj._transparency;
    return *this;
}

void Object::generateUV() {}

void Object::smooth(int level, bool is_global) {}

void Object::subdivision(SubdivisionType type, int level) {}

void Object::generateLOD(int level) {}

} // namespace Geometry
} // namespace Vernon

#include "object.h"

namespace Vernon {
namespace Geometry {

Object::Object(const std::shared_ptr<Primitive> &shape) : _shape(shape), _colidable(false), _freeze(false) {}

Object::Object(const std::string &name, const std::shared_ptr<Primitive> &shape)
    : _name(name), _shape(shape), _colidable(false), _freeze(false) {}

Object::Object(const Object &obj) { *this = obj; }

Object &Object::operator=(const Object &obj) {
    _name = obj._name;
    _shape = obj._shape->clone();
    physics_material = obj.physics_material->clone();
    _collider = obj._collider->clone();
    _colidable = obj._colidable;
    _freeze = obj._freeze;
    return *this;
}

void Object::render(Scene *scene) {}

} // namespace Geometry
} // namespace Vernon

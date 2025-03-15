#include "object_wrapper.h"
#include "primitive_wrapper.h"
#include "scene/object.h"

namespace vernon {

class ObjectWrapper::ObjectWrapperImpl {
public:
    ObjectWrapperImpl() {}
    std::shared_ptr<geometry::Object> object;
};

ObjectWrapper::ObjectWrapper(const std::string &name) : _impl(std::make_shared<ObjectWrapperImpl>()) {
    _impl->object = std::make_shared<geometry::Object>(name);
}

void ObjectWrapper::add_primitive(const std::unique_ptr<PrimitiveWrapper> &primitive) const {
    _impl->object->shape() = primitive->get_primitive();
}

void ObjectWrapper::build() const {}

std::shared_ptr<geometry::Object> ObjectWrapper::get_object() { return _impl->object; }

std::unique_ptr<ObjectWrapper> new_object(rust::Str name) {
    return std::make_unique<ObjectWrapper>(rustStr2stdString(name));
}

} // namespace vernon
#pragma once
#ifndef OBJECT_WRAPPER_H
#define OBJECT_WRAPPER_H

#include "common.h"

namespace Vernon {

class PrimitiveWrapper;

namespace Geometry {
class Object;
}

class ObjectWrapper {
public:
    ObjectWrapper(const std::string &name);
    void add_primitive(const std::unique_ptr<PrimitiveWrapper> &primitive) const;
    void build() const;
    std::shared_ptr<Geometry::Object> get_object();

private:
    class ObjectWrapperImpl;
    std::shared_ptr<ObjectWrapperImpl> _impl;
};

std::unique_ptr<ObjectWrapper> new_object(rust::Str name);

} // namespace Vernon

#endif
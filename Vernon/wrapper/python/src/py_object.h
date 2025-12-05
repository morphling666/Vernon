#ifndef VERNON_PYTHON_OBJECT_H
#define VERNON_PYTHON_OBJECT_H

#include "py_env.h"
#include "scene/object.h"

namespace vernon {

class PyObject {
public:
    PyObject(std::string name) : object_(std::make_shared<Object>(std::move(name))) {}
    const std::shared_ptr<Object> &getObject() const { return object_; }

protected:
    std::shared_ptr<Object> object_;
};

} // namespace vernon

#endif
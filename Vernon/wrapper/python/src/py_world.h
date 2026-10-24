#ifndef VERNON_PYTHON_WORLD_H
#define VERNON_PYTHON_WORLD_H

#include "api/generated/vernon_api_cpp.h"
#include "api/generated/vernon_api_python.h"

#include <stdexcept>

namespace vernon {

/// The world a Python handle names; raises when it was destroyed.
inline world::World &worldOf(const api::python::World &world) {
    auto found = api::worldTable().find(world.handle().bits, "world");
    if (!found) {
        throw std::runtime_error(found.unwrap_err().message);
    }
    return found.unwrap().get();
}

} // namespace vernon

#endif

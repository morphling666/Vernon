#ifndef VERNON_PYTHON_WORLD_H
#define VERNON_PYTHON_WORLD_H

#include "api/generated/vernon_engine_api_impl.h"

#include <stdexcept>
#include <string>

namespace vernon {

/// The world a Python handle names; raises when it was destroyed.
inline world::World &worldOf(const VernonEngineWorld &world) {
    world::World *found = api::impl::handles::find(world);
    if (found == nullptr) {
        throw std::runtime_error("world: World " + std::to_string(world.bits) + " is not alive");
    }
    return *found;
}

} // namespace vernon

#endif

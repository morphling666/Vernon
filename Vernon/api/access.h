#ifndef VERNON_API_ACCESS_H
#define VERNON_API_ACCESS_H

#include "api/generated/vernon_engine_api.h"
#include "vernon_host/bindgen.hpp"
#include "world/world.h"

#include <functional>

namespace vernon::api {

/// The Access handle of the system running on this thread, which its run receives; zero outside a run or for a system
/// declaring no world. The calls through it are checked against that system's declaration.
VernonEngineAccess systemAccess();

/// The Access handle of the whole of `world`, as `World.access` gives it; fails when its handle bits are too wide.
vh::Result<VernonEngineAccess> worldAccess(const world::World &world);

/// The world `access` reaches, when it may be used here: a system's own access only during that system's run, and a
/// world's access outside a schedule's run or in a structural system's run on that world.
vh::Result<std::reference_wrapper<world::World>> accessedWorld(VernonEngineAccess access);

} // namespace vernon::api

#endif

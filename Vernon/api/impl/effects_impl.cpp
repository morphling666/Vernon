#include "api/c_values.h"
#include "api/generated/vernon_engine_api_impl.h"
#include "utils/format.hpp"
#include "world/schedule.h"

#include <string_view>

namespace vernon::api::impl {
namespace {

/// An `io` call acts outside the process, which only a present or structural system may.
vh::Status allowIo(const VhCall &call) {
    return call.effect == VH_EFFECT_IO ? toVh(world::checkEffect()) : vh::Status{};
}

/// A `write` call on a world's entities that is no component access creates or destroys entities, or changes what no
/// component declaration covers, so only a structural system of that world may make it.
vh::Status allowWrite(const VhCall &call, const world::World &world) {
    if (call.effect == VH_EFFECT_WRITE) {
        return toVh(world::checkStructural(world));
    }
    return allowIo(call);
}

} // namespace

// A call through an Access is checked where the access resolves to its world (api/access.h), and its component
// accesses by the registry against the running system's declared reads and writes.
vh::Status allow(const VhCall &call) { return allowIo(call); }

vh::Status allow(const VhCall &call, const world::World &world) {
    // Only code outside a run and structural systems hold a world; any other system reaches its world through the
    // Access its run receives, whatever the call's effect.
    if (vh::Status whole = toVh(world::checkStructural(world)); !whole.ok()) {
        return whole;
    }
    return allowIo(call);
}

vh::Status allow(const VhCall &call, const SceneViewport & /*viewport*/) { return allowIo(call); }

vh::Status allow(const VhCall &call, const Application &app) {
    // Refused here, before the call takes the application from its handle, so a refused destroy leaves it alive.
    if (std::string_view(call.symbol) == "vernon_engine_v0_application_destroy" && app.deviceHolds() != 0) {
        return vh::fail(utils::format("the application's devices are held by {} physics worlds; destroy them first",
                                      app.deviceHolds()));
    }
    // Changing the application changes the schedule or the clock every system runs by.
    return call.effect == VH_EFFECT_READ ? vh::Status{} : toVh(world::checkEffect());
}

vh::Status allow(const VhCall &call, const Terrain &terrain) { return allowWrite(call, terrain.world()); }

vh::Status allow(const VhCall &call, const Animator &animator) { return allowWrite(call, animator.world()); }

} // namespace vernon::api::impl

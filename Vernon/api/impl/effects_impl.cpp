#include "api/c_values.h"
#include "api/generated/vernon_engine_api_impl.h"
#include "world/schedule.h"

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

vh::Status allow(const VhCall &call) { return allowIo(call); }

vh::Status allow(const VhCall &call, const world::World &world) {
    // A component access is checked by the registry against the system's declared reads and writes of that component:
    // the generic accessors bind its Struct as `call.type`, and the others name it with `accesses`.
    if (call.type != nullptr || vh_find_meta(call.meta, call.meta_count, "accesses") != nullptr) {
        return {};
    }
    return allowWrite(call, world);
}

vh::Status allow(const VhCall &call, const SceneViewport & /*viewport*/) { return allowIo(call); }

vh::Status allow(const VhCall &call, const Terrain &terrain) { return allowWrite(call, terrain.world()); }

vh::Status allow(const VhCall &call, const Animator &animator) { return allowWrite(call, animator.world()); }

} // namespace vernon::api::impl

#include "api/access.h"

#include "api/c_values.h"
#include "api/generated/vernon_engine_api_impl.h"
#include "utils/format.hpp"
#include "world/schedule.h"

namespace vernon::api {
namespace {

// An access's bits name what it reaches: a system's access is the address of the running system's declaration, which
// is aligned, so its low bit is clear; a world's access is the world's handle bits shifted up, with the low bit set.
constexpr u64 world_bit = 1;

} // namespace

VernonEngineAccess systemAccess() {
    const Option<world::RunningSystem> running = world::runningSystem();
    if (!running || running->world == nullptr) {
        return VernonEngineAccess{0};
    }
    return VernonEngineAccess{reinterpret_cast<uintptr_t>(running->declaration)};
}

vh::Result<VernonEngineAccess> worldAccess(const world::World &world) {
    const u64 bits = impl::handles::handle_of(world).bits;
    if (bits == 0) {
        return vh::fail("the world is no World handle's", vh::kInvalidHandle);
    }
    if ((bits >> 63) != 0) {
        return vh::fail(utils::format("World {} has too wide a handle for an Access", bits));
    }
    return VernonEngineAccess{(bits << 1) | world_bit};
}

vh::Result<std::reference_wrapper<world::World>> accessedWorld(VernonEngineAccess access) {
    if ((access.bits & world_bit) != 0) {
        world::World *world = impl::handles::find(VernonEngineWorld{access.bits >> 1});
        if (world == nullptr) {
            return vh::fail(utils::format("access: the world of Access {} is not alive", access.bits),
                            vh::kInvalidHandle);
        }
        if (auto whole = world::checkStructural(*world); !whole) {
            return vh::fail(std::move(whole).unwrap_err() +
                            "; its run reaches the world through the Access it receives");
        }
        return std::ref(*world);
    }
    const Option<world::RunningSystem> running = world::runningSystem();
    if (!running || access.bits == 0 || access.bits != reinterpret_cast<uintptr_t>(running->declaration)) {
        return vh::fail(
            utils::format("access: Access {} is not the running system's; a system's access lives only for its run",
                          access.bits),
            vh::kInvalidHandle);
    }
    if (running->world == nullptr) {
        return vh::fail(running->declaration->name + " runs on no world");
    }
    return std::ref(*running->world);
}

namespace impl {

vh::Result<VernonEngineAccess> world_access(const world::World &world) { return worldAccess(world); }

} // namespace impl
} // namespace vernon::api

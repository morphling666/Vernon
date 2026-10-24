#include "api/generated/vernon_api_cpp.h"
#include "backends/runtime.h"

namespace vernon::api::impl {
namespace {

std::array<u32, 2> fromC(const VernonEngineExtent &extent) { return {extent.width, extent.height}; }

} // namespace

Result<std::unique_ptr<SceneViewport>, std::string>
viewportCreate(world::World &world, const VernonEngineExtent &extent, std::string_view sky) {
    // The device refuses to shut down while a viewport's resources live, and a viewport left to the process's end
    // outlives it.
    static const bool registered = [] {
        backend::Runtime::addPreShutdownHook([] { viewportTable().clear(); });
        return true;
    }();
    static_cast<void>(registered);
    return SceneViewport::create(world, fromC(extent), std::string(sky));
}

Result<Unit, std::string> viewportResize(SceneViewport &viewport, const VernonEngineExtent &extent) {
    return viewport.resize(fromC(extent));
}

Result<VernonEngineExtent, std::string> viewportExtent(SceneViewport &viewport) {
    const std::array<u32, 2> extent = viewport.extent();
    return Ok(VernonEngineExtent{extent[0], extent[1]});
}

Result<Unit, std::string> viewportRender(SceneViewport &viewport, world::Entity camera) {
    return viewport.render(viewport.world(), camera);
}

Result<world::Entity, std::string> viewportPick(SceneViewport &viewport, u32 column, u32 row) {
    return viewport.pick({column, row}).map([](Option<world::Entity> entity) {
        return entity.value_or(world::Entity{});
    });
}

} // namespace vernon::api::impl

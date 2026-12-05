#include "api/c_values.h"
#include "api/generated/vernon_engine_api_impl.h"
#include "backends/runtime.h"
#include "render/readback.h"

namespace vernon::api::impl {
namespace {

std::array<u32, 2> fromC(const VernonEngineExtent &extent) { return {extent.width, extent.height}; }

} // namespace

vh::Result<std::unique_ptr<SceneViewport>> viewport_create(world::World &world, const VernonEngineExtent &extent,
                                                           std::string_view sky) {
    // The device refuses to shut down while a viewport's resources live, and a viewport left to the process's end
    // outlives it.
    static const bool registered = [] {
        backend::Runtime::addPreShutdownHook([] { static_cast<void>(handles::destroy_all<VernonEngineViewport>()); });
        return true;
    }();
    static_cast<void>(registered);
    return toVh(SceneViewport::create(world, fromC(extent), std::string(sky)));
}

vh::Status viewport_destroy(std::unique_ptr<SceneViewport> /*viewport*/) { return {}; }

vh::Status viewport_resize(SceneViewport &viewport, const VernonEngineExtent &extent) {
    return toVh(viewport.resize(fromC(extent)));
}

vh::Status viewport_set_look(SceneViewport &viewport, const VernonEngineViewportLook &look) {
    render::FramePost post;
    post.exposure.mode = render::ExposureMode::Fixed;
    post.exposure.compensation = look.exposure_compensation;
    post.bloom_intensity = look.bloom;
    post.contrast = look.contrast;
    post.saturation = look.saturation;
    render::FrameFog fog;
    fog.density = look.fog_density;
    fog.falloff = look.fog_falloff;
    fog.height = look.fog_height;
    fog.up = {look.fog_up[0], look.fog_up[1], look.fog_up[2]};
    viewport.setLook(post, fog);
    return {};
}

vh::Result<VernonEngineExtent> viewport_extent(const SceneViewport &viewport) {
    const std::array<u32, 2> extent = viewport.extent();
    return VernonEngineExtent{extent[0], extent[1]};
}

vh::Status viewport_render(SceneViewport &viewport, world::Entity camera) {
    return toVh(viewport.render(viewport.world(), camera));
}

vh::Result<world::Entity> viewport_pick(SceneViewport &viewport, u32 column, u32 row) {
    auto picked = viewport.pick({column, row});
    if (!picked) {
        return vh::fail(std::move(picked).unwrap_err());
    }
    return picked.unwrap().value_or(world::Entity{});
}

vh::Status viewport_capture(SceneViewport &viewport, std::string_view path) {
    auto image = render::captureTexture(viewport.display());
    if (!image) {
        return vh::fail(std::move(image).unwrap_err());
    }
    auto written = render::writePng(std::filesystem::path(path), image.unwrap());
    if (!written) {
        return vh::fail("cannot write the display to " + std::string(path) + ": " + written.unwrap_err());
    }
    return {};
}

} // namespace vernon::api::impl

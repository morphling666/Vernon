#include "scene/scene_viewport.h"

#include "asset/asset_service.h"
#include "render/readback.h"
#include "render/texture/texture_storage.h"

#include <utility>

namespace vernon {
namespace {

/// The scene's radiance without adaptation or bloom (design.md, "Scene viewports").
render::FramePost viewportPost() {
    render::FramePost post;
    post.exposure.mode = render::ExposureMode::Fixed;
    post.bloom_intensity = 0.0F;
    return post;
}

} // namespace

SceneViewport::SceneViewport(world::World &world, render::TextureCubeMap sky)
    : world_(world), sky_(std::move(sky)), post_(viewportPost()), tables_(world) {}

Result<std::unique_ptr<SceneViewport>, std::string>
SceneViewport::create(world::World &world, std::array<u32, 2> extent, const std::string &sky,
                      render::Antialiasing antialiasing,
                      std::vector<std::shared_ptr<render::FrameFeature>> extensions) {
    auto loaded = asset::AssetService::load<render::TextureCubeMap>(sky);
    if (!loaded) {
        return Err("viewport sky '" + sky + "': " + loaded.unwrap_err());
    }
    std::unique_ptr<SceneViewport> viewport(new SceneViewport(world, *std::move(loaded).unwrap()));
    auto created = viewport->createDisplay(extent);
    if (!created) {
        return Err(std::move(created).unwrap_err());
    }
    render::FrameSettings settings;
    settings.extent = extent;
    settings.sky = render::SkyKind::CubeMap;
    settings.antialiasing = antialiasing;
    settings.extensions = std::move(extensions);
    auto compiled = render::FrameGraph::compile(settings, viewport->tables_.renderScene(), viewport->tables_.geometry(),
                                                viewport->tables_.materials());
    if (!compiled) {
        return Err(std::move(compiled).unwrap_err());
    }
    viewport->frame_ = std::move(compiled).unwrap();
    return Ok(std::move(viewport));
}

Result<Unit, std::string> SceneViewport::createDisplay(std::array<u32, 2> extent) {
    render::Texture2DDescriptor descriptor;
    descriptor.size = extent;
    descriptor.format = render::TextureFormat::RGBA8UNorm;
    descriptor.usage =
        render::TextureUsage::ColorAttachment | render::TextureUsage::Sampled | render::TextureUsage::TransferSource;
    return display_.createTexture(render::defaultResidentStorage(), descriptor, {});
}

std::array<u32, 2> SceneViewport::extent() const { return display_.descriptor().size; }

Result<Unit, std::string> SceneViewport::resize(std::array<u32, 2> extent) {
    if (extent == this->extent()) {
        return Ok(unit);
    }
    auto created = createDisplay(extent);
    if (!created) {
        return created;
    }
    rendered_ = false;
    return frame_->resize(extent);
}

Result<Unit, std::string> SceneViewport::render(Source source, world::Entity camera) {
    const std::array<u32, 2> size = extent();
    auto placed = source.cast<Camera>(camera);
    if (!placed) {
        return Err("viewport camera " + placed.unwrap_err());
    }
    render::FrameView view = placed.unwrap().frameView(static_cast<f64>(size[0]) / static_cast<f64>(size[1]));
    view.seconds = seconds_.value_or(std::chrono::duration<f64>(std::chrono::steady_clock::now() - created_).count());
    auto lighting = frameLighting(source);
    if (!lighting) {
        return Err("viewport " + lighting.unwrap_err());
    }
    auto synchronized = tables_.synchronize(source);
    if (!synchronized) {
        return synchronized;
    }
    render::FrameLighting &lit = lighting.unwrap();
    lit.sky.cube_map = sky_;
    lit.sky.fog = fog_;
    lit.sky_light = 1.0F;
    auto rendered = frame_->render(view, lit, post_, display_);
    if (!rendered) {
        return rendered;
    }
    rendered_ = true;
    return Ok(unit);
}

Result<Option<world::Entity>, std::string> SceneViewport::pick(std::array<u32, 2> pixel) {
    const std::array<u32, 2> size = extent();
    if (!rendered_ || pixel[0] >= size[0] || pixel[1] >= size[1]) {
        return Ok(Option<world::Entity>());
    }
    auto finished = frame_->finish();
    if (!finished) {
        return Err(std::move(finished).unwrap_err());
    }
    auto id = render::captureUIntTexel(frame_->objectIds(), pixel[0], pixel[1]);
    if (!id) {
        return Err(std::move(id).unwrap_err());
    }
    return Ok(tables_.pick(id.unwrap()).map([](const RenderTables::Picked &picked) { return picked.entity; }));
}

Result<Unit, std::string> SceneViewport::validate() const {
    for (auto valid : {tables_.validate(world_), world_.validate()}) {
        if (!valid) {
            return valid;
        }
    }
    return frame_->validate();
}

} // namespace vernon

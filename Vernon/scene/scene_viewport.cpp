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

SceneViewport::SceneViewport(Scene &scene, render::TextureCubeMap sky)
    : scene_(scene), sky_(std::move(sky)), bridge_(scene, tables_) {}

Result<std::unique_ptr<SceneViewport>, std::string>
SceneViewport::create(Scene &scene, std::array<u32, 2> extent, const std::string &sky,
                      std::vector<std::shared_ptr<render::FrameFeature>> extensions) {
    auto loaded = asset::AssetService::load<render::TextureCubeMap>(sky);
    if (!loaded) {
        return Err("viewport sky '" + sky + "': " + loaded.unwrap_err());
    }
    std::unique_ptr<SceneViewport> viewport(new SceneViewport(scene, *std::move(loaded).unwrap()));
    auto created = viewport->createDisplay(extent);
    if (!created) {
        return Err(std::move(created).unwrap_err());
    }
    render::FrameSettings settings;
    settings.extent = extent;
    settings.sky = render::SkyKind::CubeMap;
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

Result<Unit, std::string> SceneViewport::render() {
    const std::shared_ptr<Camera> &camera = scene_.getActiveCamera();
    if (camera == nullptr) {
        return Err("the viewport's scene has no active camera");
    }
    auto synchronized = tables_.synchronize();
    if (!synchronized) {
        return synchronized;
    }
    render::FrameLighting lighting = frameLighting(scene_);
    lighting.sky.cube_map = sky_;
    auto rendered = frame_->render(frameView(*camera), lighting, viewportPost(), display_);
    if (!rendered) {
        return rendered;
    }
    rendered_ = true;
    return Ok(unit);
}

Result<Option<Object *>, std::string> SceneViewport::pick(std::array<u32, 2> pixel) {
    const std::array<u32, 2> size = extent();
    if (!rendered_ || pixel[0] >= size[0] || pixel[1] >= size[1]) {
        return Ok(Option<Object *>());
    }
    auto finished = frame_->finish();
    if (!finished) {
        return Err(std::move(finished).unwrap_err());
    }
    auto id = render::captureUIntTexel(frame_->objectIds(), pixel[0], pixel[1]);
    if (!id) {
        return Err(std::move(id).unwrap_err());
    }
    return Ok(bridge_.objectAt(id.unwrap()));
}

Result<Unit, std::string> SceneViewport::validate() const {
    for (auto valid : {tables_.validate(), bridge_.validate()}) {
        if (!valid) {
            return valid;
        }
    }
    return frame_->validate();
}

} // namespace vernon

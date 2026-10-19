#include "render_system.h"
#include "asset/asset_service.h"
#include "backends/OpenGL/opengl_impl.h"
#include "backends/runtime.h"
#include "logger/logger.h"
#include "program/core/program_asset.h"
#include "program/core/program_invocation.h"
#include "prt.h"
#include "render/render_target_scope.h"
#include "render/texture/texture_binding.h"

namespace vernon::render {

namespace {
constexpr const char *display_resolve_asset_id = "pipelines/display_resolve";
}

class AmbientPrtPass : public render::RenderPass {
public:
    AmbientPrtPass() : render::RenderPass("PRT Pass") {}
    std::unordered_map<int, std::vector<float>> &getLightTransportCoeff(Object *obj) {
        return light_transport_coeff_[obj];
    }
    std::vector<float> &getLightCoeff() { return light_coeff_; }

private:
    PrecomputedRadianceTransfer prt_;
    std::vector<float> light_coeff_;
    std::unordered_map<Object *, std::unordered_map<int, std::vector<float>>> light_transport_coeff_;
};

RenderSystem::RenderSystem(Scene *scene) : scene_(scene), renderer_(scene->getMeshRenderer()) {
    preprocessor_.collectFromRenderer(renderer_);
    auto asset = asset::AssetService::load<program::ProgramAsset>(display_resolve_asset_id);
    if (!asset) {
        VERNON_PANIC("Failed to load display resolve Program '{}': {}", display_resolve_asset_id, asset.unwrap_err());
    }
    auto resolved = asset.unwrap()->resolve();
    if (!resolved) {
        VERNON_PANIC("Failed to resolve display resolve Program '{}': {}", display_resolve_asset_id,
                     resolved.unwrap_err());
    }
    display_resolve_ = std::move(resolved).unwrap();
    display_bindings_ = std::make_unique<program::ProgramBindingSet>(display_resolve_);
    auto source = programImageBinding(scene_->renderTarget().color(0));
    if (!source) {
        VERNON_PANIC("Failed to bind Scene color for display: {}", source.unwrap_err());
    }
    auto bound = display_bindings_->bind("sceneColor", source.unwrap());
    if (!bound) {
        VERNON_PANIC("Failed to bind Scene color for display: {}", bound.unwrap_err());
    }
}

void RenderSystem::registerRenderer(Renderer *renderer) {
    renderers_.push_back(renderer);
    preprocessor_.collectFromRenderer(renderer);
}

void RenderSystem::prolog() {
    const auto &visible_chunks = scene_->getVisibleChunks();
    if (visible_chunks.version != last_visible_version_) {
        last_visible_version_ = visible_chunks.version;

        // Collect visible components from chunks
        std::vector<const Primitive3f *> visible;
        for (const auto &chunk : visible_chunks.chunks_) {
            for (auto *comp : chunk.components_) {
                visible.push_back(comp);
            }
        }
        preprocessor_.setVisibleComponents(visible);
        preprocessor_.buildInstanceBuffers();
        preprocessor_.sortTransparent(scene_->getActiveCamera().get());
    }

    // Drain all coalesced events: BVH refit (Scene), instance buffers
    // (preprocessor), bone buffers (renderer).
    scene_->flushAll();
    preprocessor_.flushAll();
    renderer_->flushAll();
}

void RenderSystem::update() {
    prolog();
    auto scope = RenderTargetScope::begin(
        backend::Runtime::immediate(), renderScopeDescriptor(scene_->renderTarget(), AttachmentLoadOperation::Clear));
    if (!scope) {
        VERNON_PANIC("Failed to begin Scene render target: {}", scope.unwrap_err());
    }
    // The previous frame's Programs, the display resolve among them, leave their own draw state behind.
    auto established = backend::Runtime::immediate().establishDrawState();
    if (!established) {
        VERNON_PANIC("Failed to establish the Engine draw state: {}", established.unwrap_err());
    }
    render_graph_.execute();

    auto finished = scope.unwrap().finish();
    if (!finished) {
        VERNON_PANIC("Failed to finish Scene render target: {}", finished.unwrap_err());
    }
    // Runs after the scope finishes: the Program draws into its own target, and every pass must have
    // written scene color before it is resolved.
    resolveDisplay();
}

void RenderSystem::resolveDisplay() {
    const Texture2D &scene_color = scene_->renderTarget().color(0);
    auto source = programImageBinding(scene_color);
    if (!source) {
        VERNON_PANIC("Failed to bind Scene color for display: {}", source.unwrap_err());
    }
    // The source is rebound every frame because Scene::resize replaces the color allocation.
    auto bound = display_bindings_->update("sceneColor", source.unwrap());
    if (!bound) {
        VERNON_PANIC("Failed to bind Scene color for display: {}", bound.unwrap_err());
    }

    const Texture2D &display = scene_->displayTarget().color(0);
    auto display_view = display.deviceViewHandle();
    if (!display_view) {
        VERNON_PANIC("Failed to resolve Scene display target: {}", display_view.unwrap_err());
    }
    program::ProgramColorTargetBinding target;
    target.location = 0;
    target.view = display_view.unwrap();
    target.extent = display.descriptor().size;
    target.retained_resource = display.resource();
    program::ProgramInvocation invocation(*display_bindings_);
    auto targeted = invocation.target(std::move(target));
    if (!targeted) {
        VERNON_PANIC("Failed to target Scene display: {}", targeted.unwrap_err());
    }
    auto counted = invocation.setVertexCount(3);
    if (!counted) {
        VERNON_PANIC("Failed to configure Scene display resolve: {}", counted.unwrap_err());
    }
    auto invoked = invocation.invoke();
    if (!invoked) {
        VERNON_PANIC("Failed to resolve Scene display target: {}", invoked.unwrap_err());
    }
}

} // namespace vernon::render

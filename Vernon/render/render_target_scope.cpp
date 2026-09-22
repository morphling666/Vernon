#include "render/render_target_scope.h"

#include <algorithm>
#include <utility>

namespace vernon::render {
namespace {

VernonRhiLoadOperation nativeLoadOperation(AttachmentLoadOperation operation) {
    switch (operation) {
    case AttachmentLoadOperation::Clear:
        return VERNON_RHI_LOAD_CLEAR;
    case AttachmentLoadOperation::Preserve:
        return VERNON_RHI_LOAD_PRESERVE;
    case AttachmentLoadOperation::Discard:
        return VERNON_RHI_LOAD_DISCARD;
    }
    return VERNON_RHI_LOAD_PRESERVE;
}

VernonRhiStoreOperation nativeStoreOperation(AttachmentStoreOperation operation) {
    return operation == AttachmentStoreOperation::Discard ? VERNON_RHI_STORE_DISCARD : VERNON_RHI_STORE_PRESERVE;
}

} // namespace

RenderScopeDescriptor renderScopeDescriptor(const RenderTarget &target, AttachmentLoadOperation load,
                                            AttachmentStoreOperation store) {
    RenderScopeDescriptor descriptor;
    descriptor.extent = {target.width(), target.height()};
    for (u32 location : target.colorLocations()) {
        RenderColorAttachment color;
        color.location = location;
        color.texture = target.color(location);
        color.load_operation = load;
        color.store_operation = store;
        descriptor.colors.push_back(std::move(color));
    }
    if (const Texture2D *depth = target.depthTexture()) {
        RenderDepthStencilAttachment attachment;
        attachment.texture = *depth;
        attachment.depth_load_operation = load;
        attachment.depth_store_operation = store;
        attachment.stencil_load_operation = load;
        attachment.stencil_store_operation = store;
        descriptor.depth_stencil = std::move(attachment);
    }
    return descriptor;
}

Result<RenderTargetScope, std::string> RenderTargetScope::begin(backend::ImmediateTargets &targets,
                                                                RenderScopeDescriptor descriptor) {
    if (descriptor.extent[0] == 0 || descriptor.extent[1] == 0 ||
        (descriptor.colors.empty() && !descriptor.depth_stencil)) {
        return Err("Render scope has no attachments or has an invalid extent");
    }
    std::vector<VernonRhiColorAttachment> colors;
    colors.reserve(descriptor.colors.size());
    for (const RenderColorAttachment &source : descriptor.colors) {
        if (source.texture.descriptor().size != descriptor.extent ||
            !textureUsageContains(source.texture.descriptor().usage, TextureUsage::ColorAttachment)) {
            return Err("Render scope color attachment does not match its extent or usage");
        }
        auto view = source.texture.deviceViewHandle();
        if (!view) {
            return Err(std::move(view).unwrap_err());
        }
        VernonRhiColorAttachment target{};
        target.view = view.unwrap();
        target.location = source.location;
        target.initial_state = VERNON_RHI_STATE_COLOR_ATTACHMENT;
        target.final_state = VERNON_RHI_STATE_COLOR_ATTACHMENT;
        target.load_operation = nativeLoadOperation(source.load_operation);
        target.store_operation = nativeStoreOperation(source.store_operation);
        std::copy(source.clear_color.begin(), source.clear_color.end(), target.clear_color);
        colors.push_back(target);
    }
    VernonRhiDepthStencilAttachment depth{};
    u32 depth_aspects = 0;
    if (descriptor.depth_stencil) {
        const RenderDepthStencilAttachment &source = *descriptor.depth_stencil;
        if (source.texture.descriptor().size != descriptor.extent ||
            !textureUsageContains(source.texture.descriptor().usage, TextureUsage::DepthStencilAttachment)) {
            return Err("Render scope depth attachment does not match its extent or usage");
        }
        auto view = source.texture.deviceViewHandle();
        if (!view) {
            return Err(std::move(view).unwrap_err());
        }
        depth.view = view.unwrap();
        depth.initial_state = VERNON_RHI_STATE_DEPTH_STENCIL_ATTACHMENT;
        depth.final_state = VERNON_RHI_STATE_DEPTH_STENCIL_ATTACHMENT;
        depth.depth_load_operation = nativeLoadOperation(source.depth_load_operation);
        depth.depth_store_operation = nativeStoreOperation(source.depth_store_operation);
        depth.clear_depth = source.clear_depth;
        depth.stencil_load_operation = nativeLoadOperation(source.stencil_load_operation);
        depth.stencil_store_operation = nativeStoreOperation(source.stencil_store_operation);
        depth.clear_stencil = source.clear_stencil;
        depth_aspects = textureRhiAspect(textureAspects(source.texture.descriptor().format));
    }
    backend::ImmediateRenderingDescriptor native;
    native.color_attachments = colors.data();
    native.color_attachment_count = colors.size();
    native.depth_stencil_attachment = descriptor.depth_stencil ? &depth : nullptr;
    native.depth_stencil_aspects = depth_aspects;
    native.width = descriptor.extent[0];
    native.height = descriptor.extent[1];
    auto begun = targets.begin(native);
    if (!begun) {
        return Err(std::move(begun).unwrap_err());
    }
    return Ok(RenderTargetScope(targets, std::move(descriptor)));
}

RenderTargetScope::RenderTargetScope(RenderTargetScope &&other) noexcept
    : targets_(std::exchange(other.targets_, nullptr)), descriptor_(std::move(other.descriptor_)),
      active_(std::exchange(other.active_, false)) {}

RenderTargetScope &RenderTargetScope::operator=(RenderTargetScope &&other) noexcept {
    if (this == &other) {
        return *this;
    }
    if (active_) {
        (void)finish();
    }
    targets_ = std::exchange(other.targets_, nullptr);
    descriptor_ = std::move(other.descriptor_);
    active_ = std::exchange(other.active_, false);
    return *this;
}

RenderTargetScope::~RenderTargetScope() {
    if (active_) {
        (void)finish();
    }
}

Result<Unit, std::string> RenderTargetScope::finish() {
    if (!active_ || targets_ == nullptr) {
        return Err("Render target scope is not active");
    }
    auto ended = targets_->end();
    if (!ended) {
        return ended;
    }
    active_ = false;
    return Ok(unit);
}

} // namespace vernon::render

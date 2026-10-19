#ifndef VERNON_RENDER_TARGET_SCOPE_H
#define VERNON_RENDER_TARGET_SCOPE_H

#include "backends/immediate.h"
#include "render/render_target.h"

#include <optional>
#include <vector>

namespace vernon::render {

enum class AttachmentLoadOperation : u8 { Clear, Preserve, Discard };
enum class AttachmentStoreOperation : u8 { Preserve, Discard };

struct RenderColorAttachment {
    u32 location{};
    Texture2D texture;
    AttachmentLoadOperation load_operation{AttachmentLoadOperation::Preserve};
    AttachmentStoreOperation store_operation{AttachmentStoreOperation::Preserve};
    /// The texture format's component class selects the member: f32 for float and unorm, u32 for uint, i32 for sint.
    VernonClearColor clear_color{{0.0F, 0.0F, 0.0F, 1.0F}};
};

struct RenderDepthStencilAttachment {
    Texture2D texture;
    AttachmentLoadOperation depth_load_operation{AttachmentLoadOperation::Preserve};
    AttachmentStoreOperation depth_store_operation{AttachmentStoreOperation::Preserve};
    f32 clear_depth{1.0F};
    AttachmentLoadOperation stencil_load_operation{AttachmentLoadOperation::Preserve};
    AttachmentStoreOperation stencil_store_operation{AttachmentStoreOperation::Preserve};
    u32 clear_stencil{};
};

struct RenderScopeDescriptor {
    std::vector<RenderColorAttachment> colors;
    std::optional<RenderDepthStencilAttachment> depth_stencil;
    std::array<u32, 2> extent{};
};

RenderScopeDescriptor renderScopeDescriptor(const RenderTarget &target,
                                            AttachmentLoadOperation load = AttachmentLoadOperation::Preserve,
                                            AttachmentStoreOperation store = AttachmentStoreOperation::Preserve);

class RenderTargetScope {
public:
    static Result<RenderTargetScope, std::string> begin(backend::ImmediateTargets &targets,
                                                        RenderScopeDescriptor descriptor);

    RenderTargetScope(const RenderTargetScope &) = delete;
    RenderTargetScope &operator=(const RenderTargetScope &) = delete;
    RenderTargetScope(RenderTargetScope &&other) noexcept;
    RenderTargetScope &operator=(RenderTargetScope &&other) noexcept;
    ~RenderTargetScope();

    Result<Unit, std::string> finish();

private:
    RenderTargetScope(backend::ImmediateTargets &targets, RenderScopeDescriptor descriptor)
        : targets_(&targets), descriptor_(std::move(descriptor)), active_(true) {}

    backend::ImmediateTargets *targets_{};
    RenderScopeDescriptor descriptor_;
    bool active_{};
};

} // namespace vernon::render

#endif

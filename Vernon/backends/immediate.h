#ifndef VERNON_BACKENDS_IMMEDIATE_H
#define VERNON_BACKENDS_IMMEDIATE_H

#include "utils/result.hpp"
#include "utils/types.h"

#include <VernonRHI.h>

#include <string>

namespace vernon::backend {

/// Backend-neutral attachment list for legacy Engine immediate scopes.
/// Long-term passes should use VernonRHI render passes instead.
struct ImmediateRenderingDescriptor {
    const VernonRhiColorAttachment *color_attachments{};
    usize color_attachment_count{};
    const VernonRhiDepthStencilAttachment *depth_stencil_attachment{};
    u32 depth_stencil_aspects{};
    u32 width{};
    u32 height{};
};

/// Optional migration capability for legacy Engine passes that still need
/// begin/end/resume around immediate draws. Not texture CRUD and not a Device.
/// OpenGL implements this; other backends may return Unsupported until those
/// passes move onto VernonRHI render passes.
class ImmediateTargets {
public:
    ImmediateTargets() = default;
    ImmediateTargets(const ImmediateTargets &) = delete;
    ImmediateTargets &operator=(const ImmediateTargets &) = delete;
    ImmediateTargets(ImmediateTargets &&) = delete;
    ImmediateTargets &operator=(ImmediateTargets &&) = delete;
    virtual ~ImmediateTargets() = default;

    virtual Result<Unit, std::string> begin(const ImmediateRenderingDescriptor &) {
        return Err("Immediate rendering is unsupported by this backend");
    }
    virtual Result<Unit, std::string> end() { return Err("Immediate rendering is unsupported by this backend"); }
    virtual Result<Unit, std::string> resume() { return Err("Immediate rendering is unsupported by this backend"); }
    virtual bool active() const { return false; }

    virtual Result<Unit, std::string> copyDepth(VernonRhiImageView, VernonRhiImageView, u32, u32) {
        return Err("Depth copy is unsupported by this backend");
    }
    virtual Result<Unit, std::string> downloadDefaultSurface(u32, u32, void *, usize) {
        return Err("Default render surface readback is unsupported by this backend");
    }
};

} // namespace vernon::backend

#endif

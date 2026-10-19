#ifndef VERNON_BACKENDS_OPENGL_IMMEDIATE_H
#define VERNON_BACKENDS_OPENGL_IMMEDIATE_H

#include "backends/immediate.h"

#include <array>
#include <vector>

namespace vernon::backend::opengl {

/// OpenGL FBO-backed ImmediateTargets for legacy Engine passes.
class ImmediateTargets final : public backend::ImmediateTargets {
public:
    explicit ImmediateTargets(VernonRhiDevice device) : device_(device) {}
    ~ImmediateTargets() override;

    Result<Unit, std::string> begin(const ImmediateRenderingDescriptor &descriptor) override;
    Result<Unit, std::string> end() override;
    Result<Unit, std::string> resume() override;
    Result<Unit, std::string> establishDrawState() override;
    bool active() const override { return !active_rendering_.empty(); }

    Result<Unit, std::string> copyDepth(VernonRhiImageView source, VernonRhiImageView destination, u32 width,
                                        u32 height) override;

private:
    struct ActiveRendering {
        u32 framebuffer{};
        i32 previous_framebuffer{};
        std::array<i32, 4> previous_viewport{};
        std::array<i32, 4> previous_scissor{};
        u8 previous_scissor_enabled{};
        u32 width{};
        u32 height{};
        std::vector<u32> discard_attachments;
    };

    ActiveRendering &pushRendering(u32 width, u32 height);
    static void resetTargetState(u32 width, u32 height);

    VernonRhiDevice device_{};
    std::vector<ActiveRendering> active_rendering_;
};

} // namespace vernon::backend::opengl

#endif

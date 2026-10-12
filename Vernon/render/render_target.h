#ifndef VERNON_RENDER_TARGET_H
#define VERNON_RENDER_TARGET_H

#include "render/texture/texture.h"

#include <optional>
#include <unordered_map>
#include <vector>

namespace vernon::render {

class RenderTarget {
public:
    RenderTarget(TextureStorage &storage, u32 width = 1920, u32 height = 1080);

    Result<Unit, std::string> attachColor(u32 location, Texture2DDescriptor descriptor,
                                          const SamplerDescriptor2D &sampler = {});
    Result<Unit, std::string> attachDepth(Texture2DDescriptor descriptor, const SamplerDescriptor2D &sampler = {});
    Result<Unit, std::string> resize(u32 width, u32 height);
    Result<Unit, std::string> validate() const;

    u32 width() const { return width_; }
    u32 height() const { return height_; }
    const Texture2D &color(u32 location) const { return colors_.at(location).texture; }
    const Texture2D &depth() const { return depth_->texture; }
    bool hasDepth() const { return depth_.has_value(); }

    std::vector<u32> colorLocations() const;
    const Texture2D *depthTexture() const { return depth_ ? &depth_->texture : nullptr; }

private:
    struct Attachment {
        Texture2DDescriptor descriptor;
        SamplerDescriptor2D sampler;
        Texture2D texture;
    };

    Result<Unit, std::string> createAttachment(Attachment &attachment, u32 width, u32 height);

    TextureStorage *storage_{};
    u32 width_{};
    u32 height_{};
    std::unordered_map<u32, Attachment> colors_;
    std::optional<Attachment> depth_;
};

} // namespace vernon::render

#endif

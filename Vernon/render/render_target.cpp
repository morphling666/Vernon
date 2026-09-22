#include "render/render_target.h"

#include <algorithm>

namespace vernon::render {

RenderTarget::RenderTarget(TextureStorage &storage, u32 width, u32 height)
    : storage_(&storage), width_(width), height_(height) {}

Result<Unit, std::string> RenderTarget::createAttachment(Attachment &attachment, u32 width, u32 height) {
    attachment.descriptor.size = {width, height};
    attachment.descriptor.mip_levels = 1;
    Texture2D texture;
    auto created = texture.createTexture(*storage_, attachment.descriptor, {}, attachment.sampler, false);
    if (!created) {
        return created;
    }
    attachment.texture = std::move(texture);
    return Ok(unit);
}

Result<Unit, std::string> RenderTarget::attachColor(u32 location, Texture2DDescriptor descriptor,
                                                    const SamplerDescriptor2D &sampler) {
    if (isDepthTextureFormat(descriptor.format)) {
        return Err("RenderTarget color attachment requires a color format");
    }
    descriptor.usage = descriptor.usage | TextureUsage::ColorAttachment;
    Attachment attachment{descriptor, sampler, {}};
    auto created = createAttachment(attachment, width_, height_);
    if (!created) {
        return created;
    }
    colors_.insert_or_assign(location, std::move(attachment));
    return validate();
}

Result<Unit, std::string> RenderTarget::attachDepth(Texture2DDescriptor descriptor,
                                                    const SamplerDescriptor2D &sampler) {
    if (!isDepthTextureFormat(descriptor.format)) {
        return Err("RenderTarget depth attachment requires a depth format");
    }
    descriptor.usage = descriptor.usage | TextureUsage::DepthStencilAttachment;
    Attachment attachment{descriptor, sampler, {}};
    auto created = createAttachment(attachment, width_, height_);
    if (!created) {
        return created;
    }
    depth_ = std::move(attachment);
    return validate();
}

Result<Unit, std::string> RenderTarget::resize(u32 width, u32 height) {
    if (width == 0 || height == 0) {
        return Err("RenderTarget extent must be non-zero");
    }
    if (width == width_ && height == height_) {
        return Ok(unit);
    }
    auto colors = colors_;
    auto depth = depth_;
    for (auto &[location, attachment] : colors) {
        (void)location;
        auto created = createAttachment(attachment, width, height);
        if (!created) {
            return created;
        }
    }
    if (depth) {
        auto created = createAttachment(*depth, width, height);
        if (!created) {
            return created;
        }
    }
    width_ = width;
    height_ = height;
    colors_ = std::move(colors);
    depth_ = std::move(depth);
    return validate();
}

Result<Unit, std::string> RenderTarget::validate() const {
    if (storage_ == nullptr || width_ == 0 || height_ == 0) {
        return Err("RenderTarget has invalid storage or extent");
    }
    const auto valid_attachment = [&](const Attachment &attachment, TextureUsage usage, bool depth) {
        return attachment.texture.valid() && attachment.descriptor.size == std::array<u32, 2>{width_, height_} &&
               attachment.texture.descriptor().size == attachment.descriptor.size &&
               textureUsageContains(attachment.descriptor.usage, usage) &&
               isDepthTextureFormat(attachment.descriptor.format) == depth;
    };
    for (const auto &[location, attachment] : colors_) {
        (void)location;
        if (!valid_attachment(attachment, TextureUsage::ColorAttachment, false)) {
            return Err("RenderTarget has an invalid color attachment");
        }
    }
    if (depth_ && !valid_attachment(*depth_, TextureUsage::DepthStencilAttachment, true)) {
        return Err("RenderTarget has an invalid depth attachment");
    }
    return Ok(unit);
}

std::vector<u32> RenderTarget::colorLocations() const {
    std::vector<u32> result;
    result.reserve(colors_.size());
    for (const auto &[location, attachment] : colors_) {
        (void)attachment;
        result.push_back(location);
    }
    std::sort(result.begin(), result.end());
    return result;
}

} // namespace vernon::render

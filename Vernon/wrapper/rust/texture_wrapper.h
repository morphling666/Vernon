#pragma once
#ifndef TEXTURE_WRAPPER_H
#define TEXTURE_WRAPPER_H

#include "common.h"

namespace Vernon {

class UIElement;

class TextureWrapper {
public:
    TextureWrapper();
    void instantiate_texture2d() const;
    void instantiate_texturecubemap() const;
    void clone_texture2d(const std::unique_ptr<TextureWrapper> &other) const;
    void clone_texturecubemap(const std::unique_ptr<TextureWrapper> &other) const;
    void create_texture2d_from_image(rust::Str img_path) const;
    void create_texturecubemap_from_image(rust::Str pos_x, rust::Str neg_x, rust::Str pos_y, rust::Str neg_y,
                                          rust::Str pos_z, rust::Str neg_z) const;
    void bind_texture2d(uint32_t sampler_id) const;
    void bind_texturecubemap(uint32_t sampler_id) const;
    void unbind_texture2d() const;
    void unbind_texturecubemap() const;
    template <typename T> T *cast() const { return _impl->cast<T>(); }

private:
    std::unique_ptr<AnyWrapperImpl> _impl;
};

std::unique_ptr<TextureWrapper> new_texture();

} // namespace Vernon
#endif
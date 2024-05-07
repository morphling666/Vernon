#include "texture_wrapper.h"
#include "render/texture.h"

namespace Vernon {

TextureWrapper::TextureWrapper() : _impl(std::make_unique<AnyWrapperImpl>()) {}

void TextureWrapper::instantiate_texture2d() const {
    Render::Texture2D *texture = new Render::Texture2D;
    _impl->init<Render::Texture2D>(texture);
}

void TextureWrapper::instantiate_texturecubemap() const {
    Render::TextureCubeMap *texture = new Render::TextureCubeMap;
    _impl->init<Render::TextureCubeMap>(texture);
}

void TextureWrapper::clone_texture2d(const std::unique_ptr<TextureWrapper> &other) const {
    if (Render::Texture2D *ptr = other->cast<Render::Texture2D>()) {
        Render::Texture2D *texture = new Render::Texture2D(*ptr);
        _impl->init<Render::Texture2D>(texture);
    }
}

void TextureWrapper::clone_texturecubemap(const std::unique_ptr<TextureWrapper> &other) const {
    if (Render::TextureCubeMap *ptr = other->cast<Render::TextureCubeMap>()) {
        Render::TextureCubeMap *texture = new Render::TextureCubeMap(*ptr);
        _impl->init<Render::TextureCubeMap>(texture);
    }
}

void TextureWrapper::create_texture2d_from_image(rust::Str img_path) const {
    cast<Render::Texture2D>()->createTexture(rustStr2stdString(img_path), GL_RGBA, GL_UNSIGNED_BYTE);
}

void TextureWrapper::create_texturecubemap_from_image(rust::Str pos_x, rust::Str neg_x, rust::Str pos_y,
                                                      rust::Str neg_y, rust::Str pos_z, rust::Str neg_z) const {
    std::vector<std::string> cube_map = {rustStr2stdString(pos_x), rustStr2stdString(neg_x), rustStr2stdString(pos_y),
                                         rustStr2stdString(neg_y), rustStr2stdString(pos_z), rustStr2stdString(neg_z)};
    cast<Render::TextureCubeMap>()->createTexture(cube_map);
}

void TextureWrapper::bind_texture2d(uint32_t sampler_id) const {
    if (Render::Texture2D *texture = cast<Render::Texture2D>()) {
        texture->bindTexture(sampler_id);
    }
}

void TextureWrapper::bind_texturecubemap(uint32_t sampler_id) const {
    if (Render::TextureCubeMap *texture = cast<Render::TextureCubeMap>()) {
        texture->bindTexture(sampler_id);
    }
}

void TextureWrapper::unbind_texture2d() const {
    if (Render::Texture2D *texture = cast<Render::Texture2D>()) {
        texture->releaseTexture();
    }
}

void TextureWrapper::unbind_texturecubemap() const {
    if (Render::TextureCubeMap *texture = cast<Render::TextureCubeMap>()) {
        texture->releaseTexture();
    }
}

std::unique_ptr<TextureWrapper> new_texture() { return std::make_unique<TextureWrapper>(); }

} // namespace Vernon
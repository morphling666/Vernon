#include "opengl_graphics_device.h"

#include "backends/OpenGL/opengl_impl.h"

#include <cassert>

namespace vernon::render {
namespace {

constexpr std::array<GLenum, static_cast<usize>(TextureTarget::Count)> texture_targets = {
    GL_TEXTURE_2D,
    GL_TEXTURE_3D,
    GL_TEXTURE_CUBE_MAP,
    GL_TEXTURE_BUFFER,
};

constexpr std::array<GLint, static_cast<usize>(TextureFormat::Count)> texture_formats = {
    GL_RED,
    GL_RG,
    GL_RGB,
    GL_RGBA,
    GL_R8,
    GL_RG8,
    GL_RGB8,
    GL_RGBA8,
    GL_SRGB8_ALPHA8,
    GL_RGBA16F,
    GL_RGBA32F,
    GL_R11F_G11F_B10F,
    GL_DEPTH_COMPONENT32F,
};

constexpr std::array<GLenum, static_cast<usize>(TexturePixelFormat::Count)> pixel_formats = {
    GL_RED, GL_RG, GL_RGB, GL_BGR, GL_RGBA, GL_BGRA, GL_DEPTH_COMPONENT, GL_DEPTH_STENCIL,
};

constexpr std::array<GLenum, static_cast<usize>(TextureDataType::Count)> data_types = {
    GL_UNSIGNED_BYTE,
    GL_FLOAT,
};

constexpr std::array<GLint, static_cast<usize>(TextureWrapMode::Count)> wrap_modes = {
    GL_REPEAT,
    GL_CLAMP_TO_EDGE,
    GL_MIRRORED_REPEAT,
};

constexpr std::array<GLint, static_cast<usize>(TextureFilterMode::Count)> filter_modes = {
    GL_NEAREST,
    GL_LINEAR,
    GL_NEAREST_MIPMAP_NEAREST,
    GL_LINEAR_MIPMAP_LINEAR,
    GL_LINEAR_MIPMAP_NEAREST,
    GL_NEAREST_MIPMAP_LINEAR,
};

static_assert(texture_targets.size() == static_cast<usize>(TextureTarget::Count));
static_assert(texture_formats.size() == static_cast<usize>(TextureFormat::Count));
static_assert(pixel_formats.size() == static_cast<usize>(TexturePixelFormat::Count));
static_assert(data_types.size() == static_cast<usize>(TextureDataType::Count));
static_assert(wrap_modes.size() == static_cast<usize>(TextureWrapMode::Count));
static_assert(filter_modes.size() == static_cast<usize>(TextureFilterMode::Count));
static_assert(static_cast<usize>(TextureCubeFace::Count) == texture_cube_face_count);

template <typename Enum, typename Native, usize Size>
Native nativeValue(Enum value, const std::array<Native, Size> &values) {
    assert(validTextureEnum(value));
    return values[static_cast<usize>(value)];
}

GLenum textureTarget(TextureTarget target) { return nativeValue(target, texture_targets); }

GLenum textureCubeFace(TextureCubeFace face) {
    assert(validTextureEnum(face));
    return GL_TEXTURE_CUBE_MAP_POSITIVE_X + static_cast<GLenum>(face);
}

GLint textureFormat(TextureFormat format) { return nativeValue(format, texture_formats); }

GLenum pixelFormat(TexturePixelFormat format) { return nativeValue(format, pixel_formats); }

GLenum dataType(TextureDataType type) { return nativeValue(type, data_types); }

GLint wrapMode(TextureWrapMode mode) { return nativeValue(mode, wrap_modes); }

GLint filterMode(TextureFilterMode mode) { return nativeValue(mode, filter_modes); }

} // namespace

Option<OpenGLVersionInfo> OpenGLGraphicsDevice::getOpenGLVersionInfo() {
    std::unordered_map<u32, u32> glsl_version_map = {
        {200, 110}, {210, 120}, {300, 130}, {310, 140}, {320, 150} // From 330 gl version is equal to glsl version
    };
    GLint major = 0;
    GLint minor = 0;
    glGetIntegerv(GL_MAJOR_VERSION, &major);
    glGetIntegerv(GL_MINOR_VERSION, &minor);

    u32 gl_version = static_cast<u32>((major * 100) + (minor * 10));
    u32 glsl_version = gl_version;
    if (glsl_version_map.count(gl_version)) {
        glsl_version = glsl_version_map[gl_version];
    } else if (gl_version < 330) {
        // did not match any version, error occur
        return none;
    }
    return OpenGLVersionInfo{gl_version, glsl_version, static_cast<u32>(major), static_cast<u32>(minor)};
}

void OpenGLGraphicsDevice::assertThread() const {
#ifndef NDEBUG
    assert(owner_thread_ == std::this_thread::get_id());
#endif
}

const OpenGLGraphicsDevice::Slot *OpenGLGraphicsDevice::slot(DeviceTextureHandle handle) const {
    if (handle.index >= slots_.size()) {
        return nullptr;
    }
    const Slot &candidate = slots_[handle.index];
    return candidate.occupied && candidate.generation == handle.generation ? &candidate : nullptr;
}

OpenGLGraphicsDevice::Slot *OpenGLGraphicsDevice::slot(DeviceTextureHandle handle) {
    if (handle.index >= slots_.size()) {
        return nullptr;
    }
    Slot &candidate = slots_[handle.index];
    return candidate.occupied && candidate.generation == handle.generation ? &candidate : nullptr;
}

template <i32 SAMPLER_DIM>
Result<DeviceTextureHandle, std::string>
OpenGLGraphicsDevice::createTexture(TextureTarget target, u32 width, u32 height, u32 depth,
                                    const TextureSamplerDescriptor<SAMPLER_DIM> &sampler) {
    assertThread();
    if (width == 0 || height == 0 || depth == 0) {
        return Err("Texture dimensions must be non-zero");
    }

    u32 index = 0;
    while (index < slots_.size() && slots_[index].occupied) {
        ++index;
    }
    if (index == slots_.size()) {
        slots_.push_back({});
    }

    Slot &new_slot = slots_[index];
    GLuint native_id = 0;
    glGenTextures(1, &native_id);
    if (native_id == 0) {
        return Err("OpenGL failed to allocate a texture");
    }
    new_slot.native_id = native_id;
    new_slot.target = textureTarget(target);
    new_slot.occupied = true;

    glBindTexture(new_slot.target, new_slot.native_id);
    glTexParameteri(new_slot.target, GL_TEXTURE_WRAP_S, wrapMode(sampler.wrap[0]));
    glTexParameteri(new_slot.target, GL_TEXTURE_WRAP_T, wrapMode(sampler.wrap[1]));
    if constexpr (SAMPLER_DIM == 3) {
        glTexParameteri(new_slot.target, GL_TEXTURE_WRAP_R, wrapMode(sampler.wrap[2]));
    }
    glTexParameteri(new_slot.target, GL_TEXTURE_MIN_FILTER, filterMode(sampler.min_filter));
    glTexParameteri(new_slot.target, GL_TEXTURE_MAG_FILTER, filterMode(sampler.mag_filter));
    glBindTexture(new_slot.target, 0);
    return Ok(DeviceTextureHandle{index, new_slot.generation});
}

Result<DeviceTextureHandle, std::string> OpenGLGraphicsDevice::createTexture(const Texture2DDescriptor &descriptor) {
    if (!validTextureDescriptorEnums(descriptor)) {
        return Err("Invalid 2D texture descriptor enum value");
    }
    return createTexture(TextureTarget::Texture2D, descriptor.size[0], descriptor.size[1], 1, descriptor.sampler);
}

Result<DeviceTextureHandle, std::string> OpenGLGraphicsDevice::createTexture(const Texture3DDescriptor &descriptor) {
    if (!validTextureDescriptorEnums(descriptor)) {
        return Err("Invalid 3D texture descriptor enum value");
    }
    return createTexture(TextureTarget::Texture3D, descriptor.size[0], descriptor.size[1], descriptor.size[2],
                         descriptor.sampler);
}

Result<DeviceTextureHandle, std::string>
OpenGLGraphicsDevice::createTexture(const TextureCubeMapDescriptor &descriptor) {
    if (!validTextureDescriptorEnums(descriptor)) {
        return Err("Invalid cube texture descriptor enum value");
    }
    return createTexture(TextureTarget::TextureCubeMap, descriptor.size[0], descriptor.size[0], 1, descriptor.sampler);
}

Result<Unit, std::string> OpenGLGraphicsDevice::uploadTexture(DeviceTextureHandle handle,
                                                              const Texture2DDescriptor &descriptor,
                                                              Texture2DMipUploadBatch uploads) {
    assertThread();
    if (!validTextureDescriptorEnums(descriptor)) {
        return Err("Invalid 2D texture descriptor enum value");
    }
    Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr) {
        return Err("Stale GPU texture handle");
    }
    if (uploads.count != 0 && uploads.uploads == nullptr) {
        return Err("Texture mip upload batch has a null uploads pointer");
    }
    glBindTexture(texture_slot->target, texture_slot->native_id);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    if (uploads.count == 0 &&
        (descriptor.usage == TextureUsage::RenderTarget || descriptor.usage == TextureUsage::SampledRenderTarget)) {
        // Render targets still need storage when they have no initial pixels.
        glTexImage2D(texture_slot->target, 0, textureFormat(descriptor.format),
                     static_cast<GLsizei>(descriptor.size[0]), static_cast<GLsizei>(descriptor.size[1]), 0,
                     pixelFormat(descriptor.pixel_format), dataType(descriptor.data_type), nullptr);
    }
    for (usize upload_index = 0; upload_index < uploads.count; ++upload_index) {
        const Texture2DMipUpload &upload = uploads.uploads[upload_index];
        glTexImage2D(texture_slot->target, static_cast<GLint>(upload.level), textureFormat(descriptor.format),
                     static_cast<GLsizei>(upload.size[0]), static_cast<GLsizei>(upload.size[1]), 0,
                     pixelFormat(descriptor.pixel_format), dataType(descriptor.data_type), upload.data[0]);
    }
    glBindTexture(texture_slot->target, 0);
    return Ok(unit);
}

Result<Unit, std::string> OpenGLGraphicsDevice::uploadTexture(DeviceTextureHandle handle,
                                                              const Texture3DDescriptor &descriptor,
                                                              Texture3DMipUploadBatch uploads) {
    assertThread();
    if (!validTextureDescriptorEnums(descriptor)) {
        return Err("Invalid 3D texture descriptor enum value");
    }
    Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr) {
        return Err("Stale GPU texture handle");
    }
    if (uploads.count != 0 && uploads.uploads == nullptr) {
        return Err("Texture mip upload batch has a null uploads pointer");
    }
    glBindTexture(texture_slot->target, texture_slot->native_id);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    for (usize upload_index = 0; upload_index < uploads.count; ++upload_index) {
        const Texture3DMipUpload &upload = uploads.uploads[upload_index];
        glTexImage3D(texture_slot->target, static_cast<GLint>(upload.level), textureFormat(descriptor.format),
                     static_cast<GLsizei>(upload.size[0]), static_cast<GLsizei>(upload.size[1]),
                     static_cast<GLsizei>(upload.size[2]), 0, pixelFormat(descriptor.pixel_format),
                     dataType(descriptor.data_type), upload.data[0]);
    }
    glBindTexture(texture_slot->target, 0);
    return Ok(unit);
}

Result<Unit, std::string> OpenGLGraphicsDevice::uploadTexture(DeviceTextureHandle handle,
                                                              const TextureCubeMapDescriptor &descriptor,
                                                              TextureCubeMapMipUploadBatch uploads) {
    assertThread();
    if (!validTextureDescriptorEnums(descriptor)) {
        return Err("Invalid cube texture descriptor enum value");
    }
    Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr) {
        return Err("Stale GPU texture handle");
    }
    if (uploads.count != 0 && uploads.uploads == nullptr) {
        return Err("Texture mip upload batch has a null uploads pointer");
    }
    glBindTexture(texture_slot->target, texture_slot->native_id);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    for (usize upload_index = 0; upload_index < uploads.count; ++upload_index) {
        const TextureCubeMapMipUpload &upload = uploads.uploads[upload_index];
        for (usize face = 0; face < upload.data.size(); ++face) {
            glTexImage2D(textureCubeFace(static_cast<TextureCubeFace>(face)), static_cast<GLint>(upload.level),
                         textureFormat(descriptor.format), static_cast<GLsizei>(upload.size[0]),
                         static_cast<GLsizei>(upload.size[0]), 0, pixelFormat(descriptor.pixel_format),
                         dataType(descriptor.data_type), upload.data[face]);
        }
    }
    glBindTexture(texture_slot->target, 0);
    return Ok(unit);
}

Result<Unit, std::string> OpenGLGraphicsDevice::generateMipmaps(DeviceTextureHandle handle) {
    assertThread();
    Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr) {
        return Err("Stale GPU texture handle");
    }
    glBindTexture(texture_slot->target, texture_slot->native_id);
    glGenerateMipmap(texture_slot->target);
    glBindTexture(texture_slot->target, 0);
    return Ok(unit);
}

Result<Unit, std::string> OpenGLGraphicsDevice::bindTexture(DeviceTextureHandle handle, u32 texture_unit) const {
    assertThread();
    const Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr) {
        return Err("Stale GPU texture handle");
    }
    glActiveTexture(GL_TEXTURE0 + texture_unit);
    glBindTexture(texture_slot->target, texture_slot->native_id);
    return Ok(unit);
}

Result<Unit, std::string> OpenGLGraphicsDevice::destroyTexture(DeviceTextureHandle handle) {
    assertThread();
    Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr) {
        return Err("Stale GPU texture handle");
    }
    const GLuint native_id = texture_slot->native_id;
    glDeleteTextures(1, &native_id);
    texture_slot->native_id = 0;
    texture_slot->target = 0;
    texture_slot->occupied = false;
    ++texture_slot->generation;
    if (texture_slot->generation == 0) {
        texture_slot->generation = 1;
    }
    return Ok(unit);
}

Result<u64, std::string> OpenGLGraphicsDevice::nativeHandle(DeviceTextureHandle handle) const {
    assertThread();
    const Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr) {
        return Err("Stale GPU texture handle");
    }
    return Ok(static_cast<u64>(texture_slot->native_id));
}

bool OpenGLGraphicsDevice::valid(DeviceTextureHandle handle) const {
    assertThread();
    return slot(handle) != nullptr;
}

u32 OpenGLGraphicsDevice::nativeTarget(TextureTarget target) {
    return validTextureEnum(target) ? textureTarget(target) : 0;
}

u32 OpenGLGraphicsDevice::nativePixelFormat(TexturePixelFormat format) {
    return validTextureEnum(format) ? pixelFormat(format) : 0;
}

u32 OpenGLGraphicsDevice::nativeDataType(TextureDataType type) { return validTextureEnum(type) ? dataType(type) : 0; }

} // namespace vernon::render

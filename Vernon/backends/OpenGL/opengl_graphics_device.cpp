#include "opengl_graphics_device.h"

#include "backends/OpenGL/opengl_impl.h"

#include <cassert>

namespace vernon::render {
namespace {

constexpr std::array<GLenum, static_cast<usize>(TextureDimension::Count)> texture_dimensions = {
    GL_TEXTURE_2D,
    GL_TEXTURE_3D,
    GL_TEXTURE_CUBE_MAP,
};

constexpr std::array<GLenum, static_cast<usize>(TextureDataFormat::Count)> data_formats = {
    GL_RED, GL_RG, GL_RGB, GL_BGR, GL_RGBA, GL_BGRA, GL_DEPTH_COMPONENT, GL_DEPTH_STENCIL, GL_STENCIL_INDEX,
};

constexpr std::array<GLenum, static_cast<usize>(TextureDataType::Count)> data_types = {
    GL_UNSIGNED_BYTE,
    GL_HALF_FLOAT,
    GL_FLOAT,
    GL_UNSIGNED_INT,
};

constexpr std::array<GLint, static_cast<usize>(SamplerAddressMode::Count)> address_modes = {
    GL_REPEAT,
    GL_CLAMP_TO_EDGE,
    GL_MIRRORED_REPEAT,
};

constexpr std::array<GLint, static_cast<usize>(SamplerFilter::Count)> filters = {
    GL_NEAREST,
    GL_LINEAR,
};

static_assert(texture_dimensions.size() == static_cast<usize>(TextureDimension::Count));
static_assert(data_formats.size() == static_cast<usize>(TextureDataFormat::Count));
static_assert(data_types.size() == static_cast<usize>(TextureDataType::Count));
static_assert(address_modes.size() == static_cast<usize>(SamplerAddressMode::Count));
static_assert(filters.size() == static_cast<usize>(SamplerFilter::Count));
static_assert(static_cast<usize>(TextureCubeFace::Count) == texture_cube_face_count);

template <typename Enum, typename Native, usize Size>
Native nativeValue(Enum value, const std::array<Native, Size> &values) {
    assert(validTextureEnum(value));
    return values[static_cast<usize>(value)];
}

GLenum textureDimension(TextureDimension dimension) { return nativeValue(dimension, texture_dimensions); }

GLenum dataFormat(TextureDataFormat format) { return nativeValue(format, data_formats); }

GLenum dataType(TextureDataType type) { return nativeValue(type, data_types); }

GLint addressMode(SamplerAddressMode mode) { return nativeValue(mode, address_modes); }

GLint samplerFilter(SamplerFilter filter) { return nativeValue(filter, filters); }

template <i32 SamplerDim>
VernonRhiSamplerDescriptor rhiSamplerDescriptor(const SamplerDescriptor<SamplerDim> &sampler) {
    VernonRhiSamplerDescriptor descriptor{};
    descriptor.struct_size = sizeof(descriptor);
    descriptor.min_filter = samplerRhiMinFilter(sampler.min_filter, sampler.mipmap_mode);
    descriptor.mag_filter = samplerRhiFilter(sampler.mag_filter);
    descriptor.mip_filter = samplerRhiMipmapMode(sampler.mipmap_mode);
    descriptor.address_u = samplerRhiAddressMode(sampler.address_modes[0]);
    descriptor.address_v = samplerRhiAddressMode(sampler.address_modes[1]);
    descriptor.address_w =
        samplerRhiAddressMode(SamplerDim == 3 ? sampler.address_modes[2] : SamplerAddressMode::Repeat);
    descriptor.max_anisotropy = sampler.max_anisotropy;
    return descriptor;
}

template <typename Upload> bool validUploadBatch(TextureUploadBatch<Upload> uploads) {
    if (uploads.count != 0 && uploads.uploads == nullptr) {
        return false;
    }
    for (usize index = 0; index < uploads.count; ++index) {
        const Upload &upload = uploads.uploads[index];
        if (upload.data == nullptr || !validTextureEnum(upload.data_format) || !validTextureEnum(upload.data_type) ||
            !validTextureAspect(upload.aspect)) {
            return false;
        }
    }
    return true;
}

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

OpenGLGraphicsDevice::~OpenGLGraphicsDevice() {
    assertThread();
    vernonRhiDestroyDevice(device_);
}

std::string OpenGLGraphicsDevice::lastError(const char *fallback) const {
    const VernonStringView error = vernonRhiDeviceGetLastError(device_);
    return error.data != nullptr && error.size != 0 ? std::string(error.data, error.size) : fallback;
}

Result<DeviceTextureHandle, std::string> OpenGLGraphicsDevice::createTexture(TextureDimension dimension,
                                                                             TextureFormat format, TextureUsage usage,
                                                                             u32 width, u32 height, u32 depth,
                                                                             u32 mip_levels) {
    assertThread();
    if (width == 0 || height == 0 || depth == 0) {
        return Err("Texture dimensions must be non-zero");
    }
    VernonRhiImageDescriptor image_descriptor{};
    image_descriptor.struct_size = sizeof(image_descriptor);
    image_descriptor.dimension = dimension == TextureDimension::Texture2D   ? VERNON_RHI_IMAGE_2D
                                 : dimension == TextureDimension::Texture3D ? VERNON_RHI_IMAGE_3D
                                                                            : VERNON_RHI_IMAGE_CUBE;
    image_descriptor.format = textureRhiFormat(format);
    image_descriptor.width = width;
    image_descriptor.height = height;
    image_descriptor.depth = depth;
    image_descriptor.mip_levels = mip_levels;
    image_descriptor.array_layers = dimension == TextureDimension::Cube ? texture_cube_face_count : 1;
    image_descriptor.sample_count = 1;
    image_descriptor.usage = textureRhiUsage(usage);
    VernonRhiImage image{};
    if (vernonRhiDeviceCreateImage(device_, &image_descriptor, &image) != VERNON_RHI_STATUS_OK) {
        return Err(lastError("VernonRHI failed to allocate an OpenGL image"));
    }
    return Ok(image);
}

Result<DeviceTextureHandle, std::string> OpenGLGraphicsDevice::createTexture(const Texture2DDescriptor &descriptor) {
    if (!validTextureDescriptor(descriptor)) {
        return Err("Invalid 2D texture descriptor");
    }
    return createTexture(TextureDimension::Texture2D, descriptor.format, descriptor.usage, descriptor.size[0],
                         descriptor.size[1], 1, descriptor.mip_levels);
}

Result<DeviceTextureHandle, std::string> OpenGLGraphicsDevice::createTexture(const Texture3DDescriptor &descriptor) {
    if (!validTextureDescriptor(descriptor)) {
        return Err("Invalid 3D texture descriptor");
    }
    return createTexture(TextureDimension::Texture3D, descriptor.format, descriptor.usage, descriptor.size[0],
                         descriptor.size[1], descriptor.size[2], descriptor.mip_levels);
}

Result<DeviceTextureHandle, std::string>
OpenGLGraphicsDevice::createTexture(const TextureCubeMapDescriptor &descriptor) {
    if (!validTextureDescriptor(descriptor)) {
        return Err("Invalid cube texture descriptor");
    }
    return createTexture(TextureDimension::Cube, descriptor.format, descriptor.usage, descriptor.size[0],
                         descriptor.size[0], 1, descriptor.mip_levels);
}

Result<Unit, std::string> OpenGLGraphicsDevice::uploadTexture(DeviceTextureHandle handle,
                                                              Texture2DUploadBatch uploads) {
    assertThread();
    if (!validUploadBatch(uploads)) {
        return Err("2D texture upload batch is invalid");
    }
    std::vector<VernonRhiImageUploadDescriptor> rhi_uploads(uploads.count);
    for (usize upload_index = 0; upload_index < uploads.count; ++upload_index) {
        const Texture2DUploadDescriptor &upload = uploads.uploads[upload_index];
        VernonRhiImageUploadDescriptor &rhi_upload = rhi_uploads[upload_index];
        rhi_upload.struct_size = sizeof(rhi_upload);
        rhi_upload.mip_level = upload.mip_level;
        rhi_upload.array_layer = upload.array_layer;
        rhi_upload.aspect = textureRhiAspect(upload.aspect);
        rhi_upload.offset_x = upload.offset[0];
        rhi_upload.offset_y = upload.offset[1];
        rhi_upload.width = upload.size[0];
        rhi_upload.height = upload.size[1];
        rhi_upload.depth = 1;
        rhi_upload.source_format = textureRhiDataFormat(upload.data_format);
        rhi_upload.source_type = textureRhiDataType(upload.data_type);
        rhi_upload.data = upload.data;
    }
    if (vernonRhiDeviceUploadImage(device_, handle, rhi_uploads.data(), rhi_uploads.size()) != VERNON_RHI_STATUS_OK) {
        return Err(lastError("VernonRHI failed to upload a 2D image"));
    }
    return Ok(unit);
}

Result<Unit, std::string> OpenGLGraphicsDevice::uploadTexture(DeviceTextureHandle handle,
                                                              Texture3DUploadBatch uploads) {
    assertThread();
    if (!validUploadBatch(uploads)) {
        return Err("3D texture upload batch is invalid");
    }
    std::vector<VernonRhiImageUploadDescriptor> rhi_uploads(uploads.count);
    for (usize upload_index = 0; upload_index < uploads.count; ++upload_index) {
        const Texture3DUploadDescriptor &upload = uploads.uploads[upload_index];
        VernonRhiImageUploadDescriptor &rhi_upload = rhi_uploads[upload_index];
        rhi_upload.struct_size = sizeof(rhi_upload);
        rhi_upload.mip_level = upload.mip_level;
        rhi_upload.array_layer = upload.array_layer;
        rhi_upload.aspect = textureRhiAspect(upload.aspect);
        rhi_upload.offset_x = upload.offset[0];
        rhi_upload.offset_y = upload.offset[1];
        rhi_upload.offset_z = upload.offset[2];
        rhi_upload.width = upload.size[0];
        rhi_upload.height = upload.size[1];
        rhi_upload.depth = upload.size[2];
        rhi_upload.source_format = textureRhiDataFormat(upload.data_format);
        rhi_upload.source_type = textureRhiDataType(upload.data_type);
        rhi_upload.data = upload.data;
    }
    if (vernonRhiDeviceUploadImage(device_, handle, rhi_uploads.data(), rhi_uploads.size()) != VERNON_RHI_STATUS_OK) {
        return Err(lastError("VernonRHI failed to upload a 3D image"));
    }
    return Ok(unit);
}

Result<Unit, std::string> OpenGLGraphicsDevice::uploadTexture(DeviceTextureHandle handle,
                                                              TextureCubeUploadBatch uploads) {
    assertThread();
    if (!validUploadBatch(uploads)) {
        return Err("Cube texture upload batch is invalid");
    }
    std::vector<VernonRhiImageUploadDescriptor> rhi_uploads(uploads.count);
    for (usize upload_index = 0; upload_index < uploads.count; ++upload_index) {
        const TextureCubeUploadDescriptor &upload = uploads.uploads[upload_index];
        VernonRhiImageUploadDescriptor &rhi_upload = rhi_uploads[upload_index];
        rhi_upload.struct_size = sizeof(rhi_upload);
        rhi_upload.mip_level = upload.mip_level;
        rhi_upload.array_layer = upload.array_layer;
        rhi_upload.aspect = textureRhiAspect(upload.aspect);
        rhi_upload.offset_x = upload.offset[0];
        rhi_upload.offset_y = upload.offset[1];
        rhi_upload.width = upload.size[0];
        rhi_upload.height = upload.size[1];
        rhi_upload.depth = 1;
        rhi_upload.source_format = textureRhiDataFormat(upload.data_format);
        rhi_upload.source_type = textureRhiDataType(upload.data_type);
        rhi_upload.data = upload.data;
    }
    if (vernonRhiDeviceUploadImage(device_, handle, rhi_uploads.data(), rhi_uploads.size()) != VERNON_RHI_STATUS_OK) {
        return Err(lastError("VernonRHI failed to upload a cube image"));
    }
    return Ok(unit);
}

Result<Unit, std::string> OpenGLGraphicsDevice::generateMipmaps(DeviceTextureHandle handle) {
    assertThread();
    if (vernonRhiDeviceGenerateImageMipmaps(device_, handle) != VERNON_RHI_STATUS_OK) {
        return Err(lastError("VernonRHI failed to generate image mipmaps"));
    }
    return Ok(unit);
}

Result<DeviceTextureViewHandle, std::string>
OpenGLGraphicsDevice::createTextureView(const TextureViewDescriptor &descriptor) {
    assertThread();
    if (!validTextureEnum(descriptor.dimension) || !validTextureEnum(descriptor.format) ||
        !validTextureAspect(descriptor.aspects) ||
        !textureAspectContains(textureAspects(descriptor.format), descriptor.aspects) ||
        descriptor.mip_level_count == 0 || descriptor.array_layer_count == 0) {
        return Err("Texture view descriptor is invalid");
    }
    VernonRhiImageViewDescriptor rhi_descriptor{};
    rhi_descriptor.struct_size = sizeof(rhi_descriptor);
    rhi_descriptor.image = descriptor.texture;
    rhi_descriptor.dimension = descriptor.dimension == TextureDimension::Texture2D   ? VERNON_RHI_IMAGE_2D
                               : descriptor.dimension == TextureDimension::Texture3D ? VERNON_RHI_IMAGE_3D
                                                                                     : VERNON_RHI_IMAGE_CUBE;
    rhi_descriptor.format = textureRhiFormat(descriptor.format);
    rhi_descriptor.aspects = textureRhiAspect(descriptor.aspects);
    rhi_descriptor.base_mip_level = descriptor.base_mip_level;
    rhi_descriptor.mip_level_count = descriptor.mip_level_count;
    rhi_descriptor.base_array_layer = descriptor.base_array_layer;
    rhi_descriptor.array_layer_count = descriptor.array_layer_count;
    DeviceTextureViewHandle handle{};
    if (vernonRhiDeviceCreateImageView(device_, &rhi_descriptor, &handle) != VERNON_RHI_STATUS_OK) {
        return Err(lastError("VernonRHI failed to create a texture image view"));
    }
    return Ok(handle);
}

Result<Unit, std::string> OpenGLGraphicsDevice::destroyTextureView(DeviceTextureViewHandle handle) {
    assertThread();
    if (vernonRhiDeviceDestroyImageView(device_, handle) != VERNON_RHI_STATUS_OK) {
        return Err(lastError("VernonRHI failed to destroy a texture image view"));
    }
    return Ok(unit);
}

Result<DeviceSamplerHandle, std::string> OpenGLGraphicsDevice::createSampler(const SamplerDescriptor2D &descriptor) {
    assertThread();
    if (!validSamplerDescriptor(descriptor)) {
        return Err("Invalid 2D sampler descriptor");
    }
    const VernonRhiSamplerDescriptor rhi_descriptor = rhiSamplerDescriptor(descriptor);
    DeviceSamplerHandle handle{};
    if (vernonRhiDeviceCreateSampler(device_, &rhi_descriptor, &handle) != VERNON_RHI_STATUS_OK) {
        return Err(lastError("VernonRHI failed to create a sampler"));
    }
    return Ok(handle);
}

Result<DeviceSamplerHandle, std::string> OpenGLGraphicsDevice::createSampler(const SamplerDescriptor3D &descriptor) {
    assertThread();
    if (!validSamplerDescriptor(descriptor)) {
        return Err("Invalid 3D sampler descriptor");
    }
    const VernonRhiSamplerDescriptor rhi_descriptor = rhiSamplerDescriptor(descriptor);
    DeviceSamplerHandle handle{};
    if (vernonRhiDeviceCreateSampler(device_, &rhi_descriptor, &handle) != VERNON_RHI_STATUS_OK) {
        return Err(lastError("VernonRHI failed to create a sampler"));
    }
    return Ok(handle);
}

Result<Unit, std::string> OpenGLGraphicsDevice::setTextureSampler(DeviceTextureHandle texture,
                                                                  const SamplerDescriptor2D &descriptor) {
    assertThread();
    if (!validSamplerDescriptor(descriptor)) {
        return Err("Invalid 2D sampler descriptor");
    }
    const VernonRhiSamplerDescriptor rhi_descriptor = rhiSamplerDescriptor(descriptor);
    if (vernonRhiDeviceSetImageSampler(device_, texture, &rhi_descriptor) != VERNON_RHI_STATUS_OK) {
        return Err(lastError("VernonRHI failed to set a texture compatibility sampler"));
    }
    return Ok(unit);
}

Result<Unit, std::string> OpenGLGraphicsDevice::setTextureSampler(DeviceTextureHandle texture,
                                                                  const SamplerDescriptor3D &descriptor) {
    assertThread();
    if (!validSamplerDescriptor(descriptor)) {
        return Err("Invalid 3D sampler descriptor");
    }
    const VernonRhiSamplerDescriptor rhi_descriptor = rhiSamplerDescriptor(descriptor);
    if (vernonRhiDeviceSetImageSampler(device_, texture, &rhi_descriptor) != VERNON_RHI_STATUS_OK) {
        return Err(lastError("VernonRHI failed to set a texture compatibility sampler"));
    }
    return Ok(unit);
}

Result<Unit, std::string> OpenGLGraphicsDevice::destroySampler(DeviceSamplerHandle handle) {
    assertThread();
    if (vernonRhiDeviceDestroySampler(device_, handle) != VERNON_RHI_STATUS_OK) {
        return Err(lastError("VernonRHI failed to destroy a sampler"));
    }
    return Ok(unit);
}

Result<Unit, std::string> OpenGLGraphicsDevice::bindTexture(DeviceTextureHandle handle, u32 texture_unit) const {
    assertThread();
    if (vernonRhiDeviceBindImage(device_, handle, texture_unit) != VERNON_RHI_STATUS_OK) {
        return Err(lastError("VernonRHI failed to bind an image"));
    }
    return Ok(unit);
}

Result<Unit, std::string> OpenGLGraphicsDevice::destroyTexture(DeviceTextureHandle handle) {
    assertThread();
    if (vernonRhiDeviceDestroyImage(device_, handle) != VERNON_RHI_STATUS_OK) {
        return Err(lastError("VernonRHI failed to destroy an image"));
    }
    return Ok(unit);
}

Result<u64, std::string> OpenGLGraphicsDevice::nativeHandle(DeviceTextureHandle handle) const {
    assertThread();
    u64 native_handle = 0;
    if (vernonRhiDeviceGetImageNativeHandle(device_, handle, &native_handle) != VERNON_RHI_STATUS_OK) {
        return Err(lastError("VernonRHI failed to query an image native handle"));
    }
    return Ok(native_handle);
}

bool OpenGLGraphicsDevice::valid(DeviceTextureHandle handle) const {
    assertThread();
    return vernonRhiDeviceIsImageValid(device_, handle) != 0;
}

u32 OpenGLGraphicsDevice::nativeDimension(TextureDimension dimension) {
    return validTextureEnum(dimension) ? textureDimension(dimension) : 0;
}

u32 OpenGLGraphicsDevice::nativeDataFormat(TextureDataFormat format) {
    return validTextureEnum(format) ? dataFormat(format) : 0;
}

u32 OpenGLGraphicsDevice::nativeDataType(TextureDataType type) { return validTextureEnum(type) ? dataType(type) : 0; }

i32 OpenGLGraphicsDevice::nativeAddressMode(SamplerAddressMode mode) {
    return validTextureEnum(mode) ? addressMode(mode) : 0;
}

i32 OpenGLGraphicsDevice::nativeFilter(SamplerFilter filter) {
    return validTextureEnum(filter) ? samplerFilter(filter) : 0;
}

} // namespace vernon::render

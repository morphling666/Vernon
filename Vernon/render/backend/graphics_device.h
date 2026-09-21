#ifndef VERNON_GRAPHICS_DEVICE_H
#define VERNON_GRAPHICS_DEVICE_H

#include "render/texture_storage.h"

#include <VernonRHI.h>

#include <string>

namespace vernon::render {

enum class GraphicsBackend : u8 { OpenGL };

class GraphicsDevice {
public:
    GraphicsDevice() = default;
    GraphicsDevice(const GraphicsDevice &) = delete;
    GraphicsDevice &operator=(const GraphicsDevice &) = delete;
    GraphicsDevice(GraphicsDevice &&) = delete;
    GraphicsDevice &operator=(GraphicsDevice &&) = delete;

    virtual Result<DeviceTextureHandle, std::string> createTexture(const Texture2DDescriptor &descriptor) = 0;
    virtual Result<DeviceTextureHandle, std::string> createTexture(const Texture3DDescriptor &descriptor) = 0;
    virtual Result<DeviceTextureHandle, std::string> createTexture(const TextureCubeMapDescriptor &descriptor) = 0;
    virtual Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle, Texture2DUploadBatch uploads) = 0;
    virtual Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle, Texture3DUploadBatch uploads) = 0;
    virtual Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle, TextureCubeUploadBatch uploads) = 0;
    virtual Result<Unit, std::string> generateMipmaps(DeviceTextureHandle handle) = 0;
    virtual Result<DeviceTextureViewHandle, std::string> createTextureView(const TextureViewDescriptor &descriptor) = 0;
    virtual Result<Unit, std::string> destroyTextureView(DeviceTextureViewHandle handle) = 0;
    virtual Result<DeviceSamplerHandle, std::string> createSampler(const SamplerDescriptor2D &descriptor) = 0;
    virtual Result<DeviceSamplerHandle, std::string> createSampler(const SamplerDescriptor3D &descriptor) = 0;
    virtual Result<Unit, std::string> setTextureSampler(DeviceTextureHandle texture,
                                                        const SamplerDescriptor2D &descriptor) = 0;
    virtual Result<Unit, std::string> setTextureSampler(DeviceTextureHandle texture,
                                                        const SamplerDescriptor3D &descriptor) = 0;
    virtual Result<Unit, std::string> destroySampler(DeviceSamplerHandle handle) = 0;
    virtual Result<Unit, std::string> bindTexture(DeviceTextureHandle handle, u32 texture_unit) const = 0;
    virtual Result<Unit, std::string> destroyTexture(DeviceTextureHandle handle) = 0;
    virtual Result<u64, std::string> nativeHandle(DeviceTextureHandle handle) const = 0;
    virtual bool valid(DeviceTextureHandle handle) const = 0;
    virtual VernonRhiDevice rhiDevice() const = 0;
    virtual ~GraphicsDevice() = default;
};

} // namespace vernon::render

#endif

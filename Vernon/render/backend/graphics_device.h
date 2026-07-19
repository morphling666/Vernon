#ifndef VERNON_GRAPHICS_DEVICE_H
#define VERNON_GRAPHICS_DEVICE_H

#include "render/texture_storage.h"

#include <limits>
#include <string>

namespace vernon::render {

enum class GraphicsBackend : u8 { OpenGL };

struct DeviceTextureHandle {
    u32 index{std::numeric_limits<u32>::max()};
    u32 generation{0};

    bool valid() const { return index != std::numeric_limits<u32>::max() && generation != 0; }
    friend bool operator==(const DeviceTextureHandle &lhs, const DeviceTextureHandle &rhs) {
        return lhs.index == rhs.index && lhs.generation == rhs.generation;
    }
};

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
    virtual Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle, const Texture2DDescriptor &descriptor,
                                                    Texture2DMipUploadBatch uploads) = 0;
    virtual Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle, const Texture3DDescriptor &descriptor,
                                                    Texture3DMipUploadBatch uploads) = 0;
    virtual Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle,
                                                    const TextureCubeMapDescriptor &descriptor,
                                                    TextureCubeMapMipUploadBatch uploads) = 0;
    virtual Result<Unit, std::string> generateMipmaps(DeviceTextureHandle handle) = 0;
    virtual Result<Unit, std::string> bindTexture(DeviceTextureHandle handle, u32 texture_unit) const = 0;
    virtual Result<Unit, std::string> destroyTexture(DeviceTextureHandle handle) = 0;
    virtual Result<u64, std::string> nativeHandle(DeviceTextureHandle handle) const = 0;
    virtual bool valid(DeviceTextureHandle handle) const = 0;
    virtual ~GraphicsDevice() = default;
};

} // namespace vernon::render

#endif

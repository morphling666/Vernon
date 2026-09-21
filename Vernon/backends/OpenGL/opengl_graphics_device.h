#ifndef VERNON_OPENGL_GRAPHICS_DEVICE_H
#define VERNON_OPENGL_GRAPHICS_DEVICE_H

#include "opengl_impl.h"
#include "render/backend/graphics_device.h"

#include <thread>

namespace vernon::render {

class OpenGLGraphicsDevice final : public GraphicsDevice {
public:
    explicit OpenGLGraphicsDevice(VernonRhiDevice device) : device_(device) {}
    ~OpenGLGraphicsDevice() override;

    static Option<OpenGLVersionInfo> getOpenGLVersionInfo();

    Result<DeviceTextureHandle, std::string> createTexture(const Texture2DDescriptor &descriptor) override;
    Result<DeviceTextureHandle, std::string> createTexture(const Texture3DDescriptor &descriptor) override;
    Result<DeviceTextureHandle, std::string> createTexture(const TextureCubeMapDescriptor &descriptor) override;
    Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle, Texture2DUploadBatch uploads) override;
    Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle, Texture3DUploadBatch uploads) override;
    Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle, TextureCubeUploadBatch uploads) override;
    Result<Unit, std::string> generateMipmaps(DeviceTextureHandle handle) override;
    Result<DeviceTextureViewHandle, std::string> createTextureView(const TextureViewDescriptor &descriptor) override;
    Result<Unit, std::string> destroyTextureView(DeviceTextureViewHandle handle) override;
    Result<DeviceSamplerHandle, std::string> createSampler(const SamplerDescriptor2D &descriptor) override;
    Result<DeviceSamplerHandle, std::string> createSampler(const SamplerDescriptor3D &descriptor) override;
    Result<Unit, std::string> setTextureSampler(DeviceTextureHandle texture,
                                                const SamplerDescriptor2D &descriptor) override;
    Result<Unit, std::string> setTextureSampler(DeviceTextureHandle texture,
                                                const SamplerDescriptor3D &descriptor) override;
    Result<Unit, std::string> destroySampler(DeviceSamplerHandle handle) override;
    Result<Unit, std::string> bindTexture(DeviceTextureHandle handle, u32 texture_unit) const override;
    Result<Unit, std::string> destroyTexture(DeviceTextureHandle handle) override;
    Result<u64, std::string> nativeHandle(DeviceTextureHandle handle) const override;
    bool valid(DeviceTextureHandle handle) const override;
    VernonRhiDevice rhiDevice() const override { return device_; }

    static u32 nativeDimension(TextureDimension dimension);
    static u32 nativeDataFormat(TextureDataFormat format);
    static u32 nativeDataType(TextureDataType type);
    static i32 nativeAddressMode(SamplerAddressMode mode);
    static i32 nativeFilter(SamplerFilter filter);

private:
    Result<DeviceTextureHandle, std::string> createTexture(TextureDimension dimension, TextureFormat format,
                                                           TextureUsage usage, u32 width, u32 height, u32 depth,
                                                           u32 mip_levels);
    std::string lastError(const char *fallback) const;
    void assertThread() const;

    std::thread::id owner_thread_{std::this_thread::get_id()};
    VernonRhiDevice device_{static_cast<u32>(VERNON_RHI_INVALID_HANDLE_INDEX), 0};
};

} // namespace vernon::render

#endif

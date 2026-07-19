#ifndef VERNON_OPENGL_GRAPHICS_DEVICE_H
#define VERNON_OPENGL_GRAPHICS_DEVICE_H

#include "opengl_impl.h"
#include "render/backend/graphics_device.h"

#include <thread>
#include <vector>

namespace vernon::render {

class OpenGLGraphicsDevice final : public GraphicsDevice {
public:
    static Option<OpenGLVersionInfo> getOpenGLVersionInfo();

    Result<DeviceTextureHandle, std::string> createTexture(const Texture2DDescriptor &descriptor) override;
    Result<DeviceTextureHandle, std::string> createTexture(const Texture3DDescriptor &descriptor) override;
    Result<DeviceTextureHandle, std::string> createTexture(const TextureCubeMapDescriptor &descriptor) override;
    Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle, const Texture2DDescriptor &descriptor,
                                            Texture2DMipUploadBatch uploads) override;
    Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle, const Texture3DDescriptor &descriptor,
                                            Texture3DMipUploadBatch uploads) override;
    Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle, const TextureCubeMapDescriptor &descriptor,
                                            TextureCubeMapMipUploadBatch uploads) override;
    Result<Unit, std::string> generateMipmaps(DeviceTextureHandle handle) override;
    Result<Unit, std::string> bindTexture(DeviceTextureHandle handle, u32 texture_unit) const override;
    Result<Unit, std::string> destroyTexture(DeviceTextureHandle handle) override;
    Result<u64, std::string> nativeHandle(DeviceTextureHandle handle) const override;
    bool valid(DeviceTextureHandle handle) const override;

    static u32 nativeTarget(TextureTarget target);
    static u32 nativePixelFormat(TexturePixelFormat format);
    static u32 nativeDataType(TextureDataType type);

private:
    struct Slot {
        u32 native_id{0};
        u32 target{0};
        u32 generation{1};
        bool occupied{false};
    };

    const Slot *slot(DeviceTextureHandle handle) const;
    Slot *slot(DeviceTextureHandle handle);
    template <i32 SAMPLER_DIM>
    Result<DeviceTextureHandle, std::string> createTexture(TextureTarget target, u32 width, u32 height, u32 depth,
                                                           const TextureSamplerDescriptor<SAMPLER_DIM> &sampler);
    void assertThread() const;

    std::thread::id owner_thread_{std::this_thread::get_id()};
    std::vector<Slot> slots_;
};

} // namespace vernon::render

#endif

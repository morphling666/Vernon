#include "arch/ui_system/window.h"
#include "render/graphics_runtime.h"
#include "render/texture.h"

#include <gtest/gtest.h>

#include <unordered_map>

namespace vernon::render {
namespace {

class MockGraphicsDevice final : public GraphicsDevice {
public:
    Result<DeviceTextureHandle, std::string> createTexture(const Texture2DDescriptor &descriptor) override {
        last_dimension = TextureDimension::Texture2D;
        last_width = descriptor.size[0];
        last_height = descriptor.size[1];
        return createHandle();
    }

    Result<DeviceTextureHandle, std::string> createTexture(const Texture3DDescriptor &descriptor) override {
        last_dimension = TextureDimension::Texture3D;
        last_width = descriptor.size[0];
        last_height = descriptor.size[1];
        last_depth = descriptor.size[2];
        return createHandle();
    }

    Result<DeviceTextureHandle, std::string> createTexture(const TextureCubeMapDescriptor &descriptor) override {
        last_dimension = TextureDimension::Cube;
        last_width = descriptor.size[0];
        last_height = descriptor.size[0];
        return createHandle();
    }

    Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle, Texture2DUploadBatch uploads) override {
        last_upload_batch_size = uploads.count;
        if (uploads.count != 0) {
            last_width = uploads.uploads[uploads.count - 1].size[0];
            last_height = uploads.uploads[uploads.count - 1].size[1];
        }
        return recordUpload(handle);
    }

    Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle, Texture3DUploadBatch uploads) override {
        last_upload_batch_size = uploads.count;
        if (uploads.count != 0) {
            last_width = uploads.uploads[uploads.count - 1].size[0];
            last_height = uploads.uploads[uploads.count - 1].size[1];
            last_depth = uploads.uploads[uploads.count - 1].size[2];
        }
        return recordUpload(handle);
    }

    Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle, TextureCubeUploadBatch uploads) override {
        last_upload_batch_size = uploads.count;
        if (uploads.count != 0) {
            const TextureCubeUploadDescriptor &upload = uploads.uploads[uploads.count - 1];
            last_width = upload.size[0];
            last_height = upload.size[1];
            for (usize upload_index = 0; upload_index < uploads.count; ++upload_index) {
                const auto &cube_upload = uploads.uploads[upload_index];
                last_cube_data[cube_upload.array_layer] = cube_upload.data;
            }
        }
        return recordUpload(handle);
    }

    Result<Unit, std::string> generateMipmaps(DeviceTextureHandle handle) override {
        return valid(handle) ? Result<Unit, std::string>(Ok(unit)) : Result<Unit, std::string>(Err("stale handle"));
    }

    Result<DeviceTextureViewHandle, std::string> createTextureView(const TextureViewDescriptor &descriptor) override {
        if (!valid(descriptor.texture)) {
            return Err("stale texture handle");
        }
        const DeviceTextureViewHandle handle{next_view_index_++, 1};
        view_handles_[handle.index] = handle.generation;
        return Ok(handle);
    }

    Result<Unit, std::string> destroyTextureView(DeviceTextureViewHandle handle) override {
        const auto found = view_handles_.find(handle.index);
        if (found == view_handles_.end() || found->second != handle.generation) {
            return Err("stale texture view handle");
        }
        view_handles_.erase(found);
        return Ok(unit);
    }

    Result<DeviceSamplerHandle, std::string> createSampler(const SamplerDescriptor2D &) override {
        return createSamplerHandle();
    }

    Result<DeviceSamplerHandle, std::string> createSampler(const SamplerDescriptor3D &) override {
        return createSamplerHandle();
    }

    Result<Unit, std::string> setTextureSampler(DeviceTextureHandle texture, const SamplerDescriptor2D &) override {
        return valid(texture) ? Result<Unit, std::string>(Ok(unit))
                              : Result<Unit, std::string>(Err("stale texture handle"));
    }

    Result<Unit, std::string> setTextureSampler(DeviceTextureHandle texture, const SamplerDescriptor3D &) override {
        return valid(texture) ? Result<Unit, std::string>(Ok(unit))
                              : Result<Unit, std::string>(Err("stale texture handle"));
    }

    Result<Unit, std::string> destroySampler(DeviceSamplerHandle handle) override {
        const auto found = sampler_handles_.find(handle.index);
        if (found == sampler_handles_.end() || found->second != handle.generation) {
            return Err("stale sampler handle");
        }
        sampler_handles_.erase(found);
        ++sampler_destroy_count;
        return Ok(unit);
    }

    Result<Unit, std::string> bindTexture(DeviceTextureHandle handle, u32) const override {
        return valid(handle) ? Result<Unit, std::string>(Ok(unit)) : Result<Unit, std::string>(Err("stale handle"));
    }

    Result<Unit, std::string> destroyTexture(DeviceTextureHandle handle) override {
        if (!valid(handle)) {
            return Err("stale handle");
        }
        native_handles_.erase(handle.index);
        ++destroy_count;
        return Ok(unit);
    }

    Result<u64, std::string> nativeHandle(DeviceTextureHandle handle) const override {
        const auto found = native_handles_.find(handle.index);
        if (found == native_handles_.end()) {
            return Err("stale handle");
        }
        return Ok(found->second);
    }

    bool valid(DeviceTextureHandle handle) const override {
        return handle.generation == 1 && native_handles_.count(handle.index) != 0;
    }

    VernonRhiDevice rhiDevice() const override { return {static_cast<u32>(VERNON_RHI_INVALID_HANDLE_INDEX), 0}; }

    usize destroy_count{0};
    usize sampler_destroy_count{0};
    usize upload_count{0};
    usize last_upload_batch_size{0};
    TextureDimension last_dimension{TextureDimension::Texture2D};
    std::array<const void *, texture_cube_face_count> last_cube_data{};
    u32 last_width{0};
    u32 last_height{0};
    u32 last_depth{0};

private:
    Result<DeviceTextureHandle, std::string> createHandle() {
        const DeviceTextureHandle handle{next_index_++, 1};
        native_handles_[handle.index] = 100 + handle.index;
        return Ok(handle);
    }

    Result<DeviceSamplerHandle, std::string> createSamplerHandle() {
        const DeviceSamplerHandle handle{next_sampler_index_++, 1};
        sampler_handles_[handle.index] = handle.generation;
        return Ok(handle);
    }

    Result<Unit, std::string> recordUpload(DeviceTextureHandle handle) {
        ++upload_count;
        return valid(handle) ? Result<Unit, std::string>(Ok(unit)) : Result<Unit, std::string>(Err("stale handle"));
    }

    u32 next_index_{0};
    u32 next_view_index_{0};
    u32 next_sampler_index_{0};
    std::unordered_map<u32, u64> native_handles_;
    std::unordered_map<u32, u32> view_handles_;
    std::unordered_map<u32, u32> sampler_handles_;
};

TEST(TextureRhiMappingTest, CoversEveryRhiImageTypeFormatAndUsage) {
    EXPECT_EQ(textureRhiDataType(TextureDataType::UInt8), VERNON_RHI_IMAGE_DATA_UINT8);
    EXPECT_EQ(textureRhiDataType(TextureDataType::Float16), VERNON_RHI_IMAGE_DATA_FLOAT16);
    EXPECT_EQ(textureRhiDataType(TextureDataType::Float32), VERNON_RHI_IMAGE_DATA_FLOAT32);
    EXPECT_EQ(textureRhiDataType(TextureDataType::UInt32), VERNON_RHI_IMAGE_DATA_UINT32);
    EXPECT_EQ(textureRhiDataFormat(TextureDataFormat::Stencil), VERNON_RHI_IMAGE_DATA_STENCIL);
    EXPECT_EQ(samplerRhiMinFilter(SamplerFilter::Nearest, SamplerMipmapMode::Linear),
              VERNON_RHI_FILTER_NEAREST_MIPMAP_LINEAR);
    EXPECT_EQ(samplerRhiMinFilter(SamplerFilter::Linear, SamplerMipmapMode::Nearest),
              VERNON_RHI_FILTER_LINEAR_MIPMAP_NEAREST);
    SamplerDescriptor2D invalid_sampler;
    invalid_sampler.max_anisotropy = 17.0F;
    EXPECT_FALSE(validSamplerDescriptor(invalid_sampler));
    EXPECT_FALSE(validTextureAspect(static_cast<TextureAspect>(0x80)));

    Texture2DDescriptor invalid_depth_usage;
    invalid_depth_usage.format = TextureFormat::D32Float;
    invalid_depth_usage.usage = TextureUsage::ColorAttachment;
    EXPECT_FALSE(validTextureDescriptor(invalid_depth_usage));

    constexpr std::array formats = {
        TextureFormat::R8UNorm,        TextureFormat::RG8UNorm,       TextureFormat::RGBA8UNorm,
        TextureFormat::RGBA8SRGB,      TextureFormat::R16Float,       TextureFormat::RGBA16Float,
        TextureFormat::R32Float,       TextureFormat::RGBA32Float,    TextureFormat::D32Float,
        TextureFormat::RGB8UNorm,      TextureFormat::RG32Float,      TextureFormat::RGB32Float,
        TextureFormat::R11G11B10Float, TextureFormat::D32FloatS8UInt,
    };
    for (TextureFormat format : formats) {
        EXPECT_NE(textureRhiFormat(format), VERNON_RHI_FORMAT_UNDEFINED);
    }

    const TextureUsage usage = TextureUsage::TransferSource | TextureUsage::TransferDestination |
                               TextureUsage::Sampled | TextureUsage::Storage | TextureUsage::ColorAttachment |
                               TextureUsage::DepthStencilAttachment;
    EXPECT_TRUE(validTextureUsage(usage));
    EXPECT_EQ(textureRhiUsage(usage), VERNON_RHI_IMAGE_TRANSFER_SOURCE | VERNON_RHI_IMAGE_TRANSFER_DESTINATION |
                                          VERNON_RHI_IMAGE_SAMPLED | VERNON_RHI_IMAGE_STORAGE |
                                          VERNON_RHI_IMAGE_COLOR_ATTACHMENT |
                                          VERNON_RHI_IMAGE_DEPTH_STENCIL_ATTACHMENT);
}

TEST(GraphicsRuntimeTest, RejectsDuplicateInitializationAndAllowsReinitialization) {
    constexpr int test_window_size = 64;
    GraphicsRuntime::shutdown();
    MainWindow first("GraphicsRuntimeTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(GraphicsRuntime::initialized());
    EXPECT_FALSE(GraphicsRuntime::initialize(GraphicsBackend::OpenGL));
    first.destroy();
    ASSERT_FALSE(GraphicsRuntime::initialized());

    MainWindow second("GraphicsRuntimeTest", test_window_size, test_window_size, 0);
    EXPECT_TRUE(GraphicsRuntime::initialized());
    second.destroy();
}

TEST(GraphicsRuntimeTest, RhiOwnsTextureLifetimeAndRejectsStaleHandles) {
    constexpr int test_window_size = 64;
    GraphicsRuntime::shutdown();
    MainWindow window("GraphicsRuntimeRhiTextureTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(GraphicsRuntime::initialized());

    GraphicsDevice &device = GraphicsRuntime::device();
    Texture2DDescriptor descriptor;
    descriptor.size = {2, 2};
    std::array<u8, 16> pixels{};
    Texture2DUploadDescriptor upload;
    upload.size = descriptor.size;
    upload.data = pixels.data();

    auto first = device.createTexture(descriptor);
    ASSERT_TRUE(first);
    const DeviceTextureHandle stale = first.unwrap();
    EXPECT_TRUE(device.uploadTexture(stale, {&upload, 1}));
    EXPECT_TRUE(device.valid(stale));
    EXPECT_TRUE(device.destroyTexture(stale));
    EXPECT_FALSE(device.valid(stale));
    EXPECT_FALSE(device.nativeHandle(stale));

    auto second = device.createTexture(descriptor);
    ASSERT_TRUE(second);
    EXPECT_EQ(second.unwrap().index, stale.index);
    EXPECT_NE(second.unwrap().generation, stale.generation);
    EXPECT_TRUE(device.destroyTexture(second.unwrap()));
    window.destroy();
}

TEST(TextureStorageTest, RejectsStaleAllocationGenerationAndDefersDeletion) {
    MockGraphicsDevice device;
    ResidentTextureStorage storage(device);
    Texture2DDescriptor descriptor;
    descriptor.size = {2, 2};
    descriptor.mip_levels = 2;
    std::array<u8, 20> pixels{};
    std::array<Texture2DUploadDescriptor, 2> uploads;
    uploads[0].size = {2, 2};
    uploads[0].data = pixels.data();
    uploads[1].mip_level = 1;
    uploads[1].size = {1, 1};
    uploads[1].data = pixels.data() + 16;
    const Texture2DUploadBatch upload_batch{uploads.data(), uploads.size()};

    auto first = storage.create(descriptor, {}, upload_batch, false);
    ASSERT_TRUE(first);
    EXPECT_EQ(device.upload_count, 1);
    EXPECT_EQ(device.last_upload_batch_size, uploads.size());
    const StorageTextureHandle stale = first.unwrap();
    storage.release(stale);
    EXPECT_FALSE(storage.valid(stale));
    EXPECT_EQ(device.destroy_count, 0);

    auto second = storage.create(descriptor, {}, upload_batch, false);
    ASSERT_TRUE(second);
    EXPECT_EQ(second.unwrap().index, stale.index);
    EXPECT_NE(second.unwrap().generation, stale.generation);
    storage.flush();
    EXPECT_EQ(device.destroy_count, 1);
    EXPECT_EQ(device.sampler_destroy_count, 1);
}

TEST(TextureStorageTest, VirtualStorageFailsExplicitlyByDimension) {
    MockGraphicsDevice device;
    VirtualTextureStorage storage(device);
    Texture2DDescriptor descriptor_2d;
    auto two_dimensional = storage.create(descriptor_2d, {}, {}, false);
    ASSERT_FALSE(two_dimensional);
    EXPECT_NE(two_dimensional.unwrap_err().find("Unsupported:"), std::string::npos);

    Texture3DDescriptor descriptor_3d;
    auto three_dimensional = storage.create(descriptor_3d, {}, {}, false);
    ASSERT_FALSE(three_dimensional);
    EXPECT_NE(three_dimensional.unwrap_err().find("UnsupportedDimension"), std::string::npos);

    TextureCubeMapDescriptor cube_descriptor;
    auto cube = storage.create(cube_descriptor, {}, {}, false);
    ASSERT_FALSE(cube);
    EXPECT_NE(cube.unwrap_err().find("UnsupportedDimension"), std::string::npos);
}

TEST(TextureValueTest, CopiesShareAllocationAndRecreateDetachesOneValue) {
    MockGraphicsDevice device;
    ResidentTextureStorage storage(device);
    Texture2DDescriptor descriptor;
    descriptor.size = {1, 1};
    std::array<u8, 4> pixels{};
    Texture2DUploadDescriptor upload;
    upload.size = descriptor.size;
    upload.data = pixels.data();

    Texture2D first;
    ASSERT_TRUE(first.createTexture(storage, descriptor, {&upload, 1}));
    Texture2D copy = first;
    EXPECT_EQ(first.textureId(), copy.textureId());

    ASSERT_TRUE(first.createTexture(storage, descriptor, {&upload, 1}));
    EXPECT_NE(first.textureId(), copy.textureId());
    copy.releaseTexture();
    storage.flush();
    EXPECT_EQ(device.destroy_count, 1);
}

TEST(TextureValueTest, CreationPreservesTextureAndDefaultSamplerDescriptors) {
    MockGraphicsDevice device;
    ResidentTextureStorage storage(device);
    Texture2DDescriptor descriptor;
    descriptor.size = {4, 6};
    descriptor.format = TextureFormat::RGBA8SRGB;
    SamplerDescriptor2D sampler;
    sampler.address_modes = {SamplerAddressMode::ClampToEdge, SamplerAddressMode::MirroredRepeat};
    sampler.min_filter = SamplerFilter::Nearest;
    sampler.mag_filter = SamplerFilter::Nearest;
    sampler.mipmap_mode = SamplerMipmapMode::Nearest;

    Texture2D texture;
    ASSERT_TRUE(texture.createTexture(storage, descriptor, {}, sampler));
    EXPECT_EQ(texture.descriptor().size, descriptor.size);
    EXPECT_EQ(texture.descriptor().format, TextureFormat::RGBA8SRGB);
    EXPECT_EQ(texture.defaultSampler(), sampler);
}

TEST(TextureValueTest, ResidentTexture3DUploadPreservesAllDimensions) {
    MockGraphicsDevice device;
    ResidentTextureStorage storage(device);
    Texture3DDescriptor descriptor;
    descriptor.size = {3, 5, 7};
    std::array<u8, 4> pixels{};
    Texture3DUploadDescriptor upload;
    upload.size = descriptor.size;
    upload.data = pixels.data();

    Texture3D texture;
    ASSERT_TRUE(texture.createTexture(storage, descriptor, {&upload, 1}));
    EXPECT_EQ(device.last_dimension, TextureDimension::Texture3D);
    EXPECT_EQ(device.last_width, 3);
    EXPECT_EQ(device.last_height, 5);
    EXPECT_EQ(device.last_depth, 7);
}

TEST(TextureStorageTest, RejectsInvalidDescriptorEnumsBeforeDeviceCreation) {
    MockGraphicsDevice device;
    ResidentTextureStorage storage(device);
    Texture2DDescriptor descriptor;
    descriptor.format = static_cast<TextureFormat>(255);

    auto created = storage.create(descriptor, {}, {}, false);
    ASSERT_FALSE(created);
    EXPECT_NE(created.unwrap_err().find("invalid"), std::string::npos);
    EXPECT_EQ(device.upload_count, 0);
}

TEST(TextureStorageTest, ResidentCubeTexturePreservesFaceLayers) {
    MockGraphicsDevice device;
    ResidentTextureStorage storage(device);
    TextureCubeMapDescriptor descriptor;

    std::array<u8, texture_cube_face_count> face_pixels{};
    std::array<TextureCubeUploadDescriptor, texture_cube_face_count> uploads;
    for (usize face = 0; face < uploads.size(); ++face) {
        uploads[face].array_layer = static_cast<u32>(face);
        uploads[face].data = &face_pixels[face];
    }
    ASSERT_TRUE(storage.create(descriptor, {}, {uploads.data(), uploads.size()}, false));
    EXPECT_EQ(device.last_dimension, TextureDimension::Cube);
    EXPECT_EQ(device.upload_count, 1);
    for (usize face = 0; face < uploads.size(); ++face) {
        EXPECT_EQ(device.last_cube_data[face], uploads[face].data);
    }
}

} // namespace
} // namespace vernon::render

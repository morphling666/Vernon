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
        last_target = TextureTarget::Texture2D;
        last_width = descriptor.size[0];
        last_height = descriptor.size[1];
        return createHandle();
    }

    Result<DeviceTextureHandle, std::string> createTexture(const Texture3DDescriptor &descriptor) override {
        last_target = TextureTarget::Texture3D;
        last_width = descriptor.size[0];
        last_height = descriptor.size[1];
        last_depth = descriptor.size[2];
        return createHandle();
    }

    Result<DeviceTextureHandle, std::string> createTexture(const TextureCubeMapDescriptor &descriptor) override {
        last_target = TextureTarget::TextureCubeMap;
        last_width = descriptor.size[0];
        last_height = descriptor.size[0];
        return createHandle();
    }

    Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle, const Texture2DDescriptor &,
                                            Texture2DMipUploadBatch uploads) override {
        last_upload_batch_size = uploads.count;
        if (uploads.count != 0) {
            last_width = uploads.uploads[uploads.count - 1].size[0];
            last_height = uploads.uploads[uploads.count - 1].size[1];
        }
        return recordUpload(handle);
    }

    Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle, const Texture3DDescriptor &,
                                            Texture3DMipUploadBatch uploads) override {
        last_upload_batch_size = uploads.count;
        if (uploads.count != 0) {
            last_width = uploads.uploads[uploads.count - 1].size[0];
            last_height = uploads.uploads[uploads.count - 1].size[1];
            last_depth = uploads.uploads[uploads.count - 1].size[2];
        }
        return recordUpload(handle);
    }

    Result<Unit, std::string> uploadTexture(DeviceTextureHandle handle, const TextureCubeMapDescriptor &,
                                            TextureCubeMapMipUploadBatch uploads) override {
        last_upload_batch_size = uploads.count;
        if (uploads.count != 0) {
            const TextureCubeMapMipUpload &upload = uploads.uploads[uploads.count - 1];
            last_width = upload.size[0];
            last_height = upload.size[0];
            last_cube_data = upload.data;
        }
        return recordUpload(handle);
    }

    Result<Unit, std::string> generateMipmaps(DeviceTextureHandle handle) override {
        return valid(handle) ? Result<Unit, std::string>(Ok(unit)) : Result<Unit, std::string>(Err("stale handle"));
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

    usize destroy_count{0};
    usize upload_count{0};
    usize last_upload_batch_size{0};
    TextureTarget last_target{TextureTarget::Texture2D};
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

    Result<Unit, std::string> recordUpload(DeviceTextureHandle handle) {
        ++upload_count;
        return valid(handle) ? Result<Unit, std::string>(Ok(unit)) : Result<Unit, std::string>(Err("stale handle"));
    }

    u32 next_index_{0};
    std::unordered_map<u32, u64> native_handles_;
};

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

TEST(TextureStorageTest, RejectsStaleAllocationGenerationAndDefersDeletion) {
    MockGraphicsDevice device;
    ResidentTextureStorage storage(device);
    Texture2DDescriptor descriptor;
    const std::array<Texture2DMipUpload, 2> uploads = {
        Texture2DMipUpload{0, {2, 2}, {nullptr}},
        Texture2DMipUpload{1, {1, 1}, {nullptr}},
    };
    const Texture2DMipUploadBatch upload_batch{uploads.data(), uploads.size()};

    auto first = storage.create(descriptor, upload_batch);
    ASSERT_TRUE(first);
    EXPECT_EQ(device.upload_count, 1);
    EXPECT_EQ(device.last_upload_batch_size, uploads.size());
    const StorageTextureHandle stale = first.unwrap();
    storage.release(stale);
    EXPECT_FALSE(storage.valid(stale));
    EXPECT_EQ(device.destroy_count, 0);

    auto second = storage.create(descriptor, upload_batch);
    ASSERT_TRUE(second);
    EXPECT_EQ(second.unwrap().index, stale.index);
    EXPECT_NE(second.unwrap().generation, stale.generation);
    storage.flush();
    EXPECT_EQ(device.destroy_count, 1);
}

TEST(TextureStorageTest, VirtualStorageFailsExplicitlyByDimension) {
    MockGraphicsDevice device;
    VirtualTextureStorage storage(device);
    Texture2DDescriptor descriptor_2d;
    auto two_dimensional = storage.create(descriptor_2d, {});
    ASSERT_FALSE(two_dimensional);
    EXPECT_NE(two_dimensional.unwrap_err().find("Unsupported:"), std::string::npos);

    Texture3DDescriptor descriptor_3d;
    auto three_dimensional = storage.create(descriptor_3d, {});
    ASSERT_FALSE(three_dimensional);
    EXPECT_NE(three_dimensional.unwrap_err().find("UnsupportedDimension"), std::string::npos);

    TextureCubeMapDescriptor cube_descriptor;
    auto cube = storage.create(cube_descriptor, {});
    ASSERT_FALSE(cube);
    EXPECT_NE(cube.unwrap_err().find("UnsupportedDimension"), std::string::npos);
}

TEST(TextureValueTest, CopiesShareAllocationAndRecreateDetachesOneValue) {
    MockGraphicsDevice device;
    ResidentTextureStorage storage(device);
    Texture2DDescriptor descriptor;
    descriptor.size = {1, 1};
    descriptor.sampler.min_filter = TextureFilterMode::Linear;
    descriptor.sampler.mag_filter = TextureFilterMode::Linear;
    const Texture2DMipUpload upload{0, descriptor.size, {nullptr}};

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

TEST(TextureValueTest, DescriptorCreationPreservesCompatibilityMetadata) {
    MockGraphicsDevice device;
    ResidentTextureStorage storage(device);
    Texture2DDescriptor descriptor;
    descriptor.size = {4, 6};
    descriptor.format = TextureFormat::SRGB8Alpha8;
    descriptor.pixel_format = TexturePixelFormat::BGRA;
    descriptor.data_type = TextureDataType::UInt8;
    descriptor.sampler.wrap = {TextureWrapMode::ClampToEdge, TextureWrapMode::MirroredRepeat};
    descriptor.sampler.min_filter = TextureFilterMode::NearestMipmapNearest;
    descriptor.sampler.mag_filter = TextureFilterMode::Nearest;

    Texture2D texture;
    ASSERT_TRUE(texture.createTexture(storage, descriptor, {}));
    EXPECT_EQ(texture.descriptor().size, descriptor.size);
    EXPECT_EQ(texture.descriptor().format, TextureFormat::SRGB8Alpha8);
    EXPECT_EQ(texture.descriptor().pixel_format, TexturePixelFormat::BGRA);
    EXPECT_EQ(texture.descriptor().data_type, TextureDataType::UInt8);
    EXPECT_EQ(texture.descriptor().sampler.wrap, descriptor.sampler.wrap);
    EXPECT_EQ(texture.descriptor().sampler.min_filter, TextureFilterMode::NearestMipmapNearest);
    EXPECT_EQ(texture.descriptor().sampler.mag_filter, TextureFilterMode::Nearest);
}

TEST(TextureValueTest, ResidentTexture3DUploadPreservesAllDimensions) {
    MockGraphicsDevice device;
    ResidentTextureStorage storage(device);
    Texture3DDescriptor descriptor;
    descriptor.size = {3, 5, 7};
    descriptor.sampler.min_filter = TextureFilterMode::Linear;
    descriptor.sampler.mag_filter = TextureFilterMode::Linear;
    const Texture3DMipUpload upload{0, descriptor.size, {nullptr}};

    Texture3D texture;
    ASSERT_TRUE(texture.createTexture(storage, descriptor, {&upload, 1}));
    EXPECT_EQ(device.last_target, TextureTarget::Texture3D);
    EXPECT_EQ(device.last_width, 3);
    EXPECT_EQ(device.last_height, 5);
    EXPECT_EQ(device.last_depth, 7);
}

TEST(TextureStorageTest, RejectsInvalidDescriptorEnumsBeforeDeviceCreation) {
    MockGraphicsDevice device;
    ResidentTextureStorage storage(device);
    Texture2DDescriptor descriptor;
    descriptor.format = static_cast<TextureFormat>(255);

    auto created = storage.create(descriptor, {});
    ASSERT_FALSE(created);
    EXPECT_NE(created.unwrap_err().find("invalid enum"), std::string::npos);
    EXPECT_EQ(device.upload_count, 0);
}

TEST(TextureStorageTest, ResidentCubeTexturePreservesFaceLayers) {
    MockGraphicsDevice device;
    ResidentTextureStorage storage(device);
    TextureCubeMapDescriptor descriptor;

    std::array<u8, texture_cube_face_count> face_pixels{};
    TextureCubeMapMipUpload upload;
    for (usize face = 0; face < upload.data.size(); ++face) {
        upload.data[face] = &face_pixels[face];
    }
    ASSERT_TRUE(storage.create(descriptor, {&upload, 1}));
    EXPECT_EQ(device.last_target, TextureTarget::TextureCubeMap);
    EXPECT_EQ(device.upload_count, 1);
    EXPECT_EQ(device.last_cube_data, upload.data);
}

} // namespace
} // namespace vernon::render

#include "arch/ui_system/window.h"
#include "backends/runtime.h"
#include "render/render_target.h"
#include "render/texture.h"

#include <gtest/gtest.h>

namespace vernon::render {
namespace {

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

TEST(BackendRuntimeTest, RejectsDuplicateInitializationAndAllowsReinitialization) {
    constexpr int test_window_size = 64;
    backend::Runtime::shutdown();
    MainWindow first("BackendRuntimeTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());
    EXPECT_FALSE(backend::Runtime::initialize(backend::DeviceBackend::OpenGL));
    first.destroy();
    ASSERT_FALSE(backend::Runtime::initialized());

    MainWindow second("BackendRuntimeTest", test_window_size, test_window_size, 0);
    EXPECT_TRUE(backend::Runtime::initialized());
    second.destroy();
}

TEST(BackendRuntimeTest, RhiOwnsTextureLifetimeAndRejectsStaleHandles) {
    constexpr int test_window_size = 64;
    backend::Runtime::shutdown();
    MainWindow window("BackendRuntimeRhiTextureTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());

    ResidentTextureStorage &storage = defaultResidentStorage();
    Texture2DDescriptor descriptor;
    descriptor.size = {2, 2};
    std::array<u8, 16> pixels{};
    Texture2DUploadDescriptor upload;
    upload.size = descriptor.size;
    upload.data = pixels.data();

    auto first = storage.create(descriptor, {}, {&upload, 1}, false);
    ASSERT_TRUE(first);
    const StorageTextureHandle stale = first.unwrap();
    auto stale_device = storage.deviceHandle(stale);
    ASSERT_TRUE(stale_device);
    EXPECT_TRUE(storage.valid(stale));
    storage.release(stale);
    storage.flush();
    EXPECT_FALSE(storage.valid(stale));
    EXPECT_FALSE(storage.nativeHandle(stale));
    EXPECT_EQ(vernonRhiDeviceIsImageValid(backend::Runtime::rhiDevice(), stale_device.unwrap()), 0);

    auto second = storage.create(descriptor, {}, {&upload, 1}, false);
    ASSERT_TRUE(second);
    EXPECT_EQ(second.unwrap().index, stale.index);
    EXPECT_NE(second.unwrap().generation, stale.generation);
    storage.release(second.unwrap());
    storage.flush();
    window.destroy();
}

TEST(TextureStorageTest, RejectsStaleAllocationGenerationAndDefersDeletion) {
    constexpr int test_window_size = 64;
    backend::Runtime::shutdown();
    MainWindow window("TextureStorageDeferTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());

    ResidentTextureStorage storage(backend::Runtime::rhiDevice());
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
    const StorageTextureHandle stale = first.unwrap();
    auto live_handle = storage.deviceHandle(stale);
    ASSERT_TRUE(live_handle);
    storage.release(stale);
    EXPECT_FALSE(storage.valid(stale));
    EXPECT_NE(vernonRhiDeviceIsImageValid(backend::Runtime::rhiDevice(), live_handle.unwrap()), 0);

    auto second = storage.create(descriptor, {}, upload_batch, false);
    ASSERT_TRUE(second);
    EXPECT_EQ(second.unwrap().index, stale.index);
    EXPECT_NE(second.unwrap().generation, stale.generation);
    storage.flush();
    EXPECT_EQ(vernonRhiDeviceIsImageValid(backend::Runtime::rhiDevice(), live_handle.unwrap()), 0);
    window.destroy();
}

TEST(TextureStorageTest, VirtualStorageFailsExplicitlyByDimension) {
    VirtualTextureStorage storage;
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

TEST(RenderTargetTest, OwnsLogicalColorAndSampleableDepthAttachments) {
    constexpr int test_window_size = 64;
    backend::Runtime::shutdown();
    MainWindow window("RenderTargetTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());

    ResidentTextureStorage storage(backend::Runtime::rhiDevice());
    RenderTarget target(storage, 64, 32);

    Texture2DDescriptor color;
    color.format = TextureFormat::RGBA16Float;
    ASSERT_TRUE(target.attachColor(2, color));
    Texture2DDescriptor depth;
    depth.format = TextureFormat::D32FloatS8UInt;
    ASSERT_TRUE(target.attachDepth(depth));
    ASSERT_TRUE(target.validate());

    EXPECT_EQ(target.colorLocations(), std::vector<u32>({2}));
    EXPECT_EQ(target.color(2).descriptor().size, (std::array<u32, 2>{64, 32}));
    EXPECT_TRUE(textureUsageContains(target.depth().descriptor().usage, TextureUsage::DepthStencilAttachment));

    const DeviceTextureHandle original_color = target.color(2).deviceHandle().unwrap();
    ASSERT_TRUE(target.resize(16, 8));
    ASSERT_TRUE(target.validate());
    EXPECT_EQ(target.color(2).descriptor().size, (std::array<u32, 2>{16, 8}));
    const DeviceTextureHandle resized_color = target.color(2).deviceHandle().unwrap();
    EXPECT_TRUE(resized_color.index != original_color.index || resized_color.generation != original_color.generation);
    EXPECT_FALSE(target.attachColor(0, depth));
    EXPECT_FALSE(target.attachDepth(color));
    window.destroy();
}

TEST(TextureValueTest, CopiesShareAllocationAndRecreateDetachesOneValue) {
    constexpr int test_window_size = 64;
    backend::Runtime::shutdown();
    MainWindow window("TextureValueCopyTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());

    ResidentTextureStorage storage(backend::Runtime::rhiDevice());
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
    const DeviceTextureHandle detached = copy.deviceHandle().unwrap();
    copy.releaseTexture();
    storage.flush();
    EXPECT_EQ(vernonRhiDeviceIsImageValid(backend::Runtime::rhiDevice(), detached), 0);
    window.destroy();
}

TEST(TextureValueTest, CreationPreservesTextureAndDefaultSamplerDescriptors) {
    constexpr int test_window_size = 64;
    backend::Runtime::shutdown();
    MainWindow window("TextureValueDescriptorTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());

    ResidentTextureStorage storage(backend::Runtime::rhiDevice());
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
    window.destroy();
}

TEST(TextureValueTest, ResidentTexture3DUploadPreservesAllDimensions) {
    constexpr int test_window_size = 64;
    backend::Runtime::shutdown();
    MainWindow window("TextureValue3DTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());

    ResidentTextureStorage storage(backend::Runtime::rhiDevice());
    Texture3DDescriptor descriptor;
    descriptor.size = {3, 5, 7};
    std::array<u8, 4> pixels{};
    Texture3DUploadDescriptor upload;
    upload.size = descriptor.size;
    upload.data = pixels.data();

    Texture3D texture;
    ASSERT_TRUE(texture.createTexture(storage, descriptor, {&upload, 1}));
    EXPECT_EQ(texture.descriptor().size, descriptor.size);
    window.destroy();
}

TEST(TextureStorageTest, RejectsInvalidDescriptorEnumsBeforeDeviceCreation) {
    constexpr int test_window_size = 64;
    backend::Runtime::shutdown();
    MainWindow window("TextureInvalidDescriptorTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());

    ResidentTextureStorage storage(backend::Runtime::rhiDevice());
    Texture2DDescriptor descriptor;
    descriptor.format = static_cast<TextureFormat>(255);

    auto created = storage.create(descriptor, {}, {}, false);
    ASSERT_FALSE(created);
    EXPECT_NE(created.unwrap_err().find("invalid"), std::string::npos);
    window.destroy();
}

TEST(TextureStorageTest, ResidentCubeTexturePreservesFaceLayers) {
    constexpr int test_window_size = 64;
    backend::Runtime::shutdown();
    MainWindow window("TextureCubeTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());

    ResidentTextureStorage storage(backend::Runtime::rhiDevice());
    TextureCubeMapDescriptor descriptor;

    std::array<u8, texture_cube_face_count> face_pixels{};
    std::array<TextureCubeUploadDescriptor, texture_cube_face_count> uploads;
    for (usize face = 0; face < uploads.size(); ++face) {
        uploads[face].array_layer = static_cast<u32>(face);
        uploads[face].data = &face_pixels[face];
    }
    auto created = storage.create(descriptor, {}, {uploads.data(), uploads.size()}, false);
    ASSERT_TRUE(created);
    EXPECT_TRUE(storage.valid(created.unwrap()));
    window.destroy();
}

} // namespace
} // namespace vernon::render

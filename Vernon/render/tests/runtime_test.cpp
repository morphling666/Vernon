#include "app/ui/window.h"
#include "backends/runtime.h"
#include "render/readback.h"
#include "render/texture/texture.h"
#include "render/texture/texture_binding.h"

#include <gtest/gtest.h>

#include <limits>

namespace vernon::render {
namespace {

/// Reads one texel of `image`, which succeeds only while the image lives.
bool readsTexel(DeviceTextureHandle image) {
    VernonHalImageRead read{};
    std::array<u8, 4> texel{};
    read.region.aspect = VERNON_IMAGE_ASPECT_COLOR;
    read.region.width = 1;
    read.region.height = 1;
    read.region.depth = 1;
    read.region.data_format = VERNON_HAL_IMAGE_DATA_RGBA;
    read.region.data_type = VERNON_HAL_IMAGE_DATA_UINT8;
    read.destination = texel.data();
    read.size = texel.size();
    return vernonHalImageRead(image, &read, 1) == VERNON_HAL_OK;
}

TEST(TextureHalMappingTest, CoversEveryHalImageTypeFormatAndUsage) {
    EXPECT_EQ(textureHalDataType(TextureDataType::UInt8).unwrap(), VERNON_HAL_IMAGE_DATA_UINT8);
    EXPECT_EQ(textureHalDataType(TextureDataType::Float16).unwrap(), VERNON_HAL_IMAGE_DATA_FLOAT16);
    EXPECT_EQ(textureHalDataType(TextureDataType::Float32).unwrap(), VERNON_HAL_IMAGE_DATA_FLOAT32);
    EXPECT_EQ(textureHalDataType(TextureDataType::UInt32).unwrap(), VERNON_HAL_IMAGE_DATA_UINT32);
    EXPECT_EQ(textureHalDataFormat(TextureDataFormat::Stencil).unwrap(), VERNON_HAL_IMAGE_DATA_STENCIL);
    SamplerDescriptor3D mixed_filters;
    mixed_filters.min_filter = SamplerFilter::Nearest;
    mixed_filters.mag_filter = SamplerFilter::Linear;
    mixed_filters.mipmap_mode = SamplerMipmapMode::Linear;
    const VernonHalSamplerDescriptor hal_sampler = halSamplerDescriptor(mixed_filters);
    EXPECT_EQ(hal_sampler.min_filter, VERNON_HAL_FILTER_NEAREST);
    EXPECT_EQ(hal_sampler.mag_filter, VERNON_HAL_FILTER_LINEAR);
    EXPECT_EQ(hal_sampler.mip_filter, VERNON_HAL_FILTER_LINEAR);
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
        TextureFormat::R11G11B10Float, TextureFormat::D32FloatS8UInt, TextureFormat::R32UInt,
        TextureFormat::RG16Float,
    };
    for (TextureFormat format : formats) {
        EXPECT_TRUE(textureHalFormat(format));
    }

    const TextureUsage usage = TextureUsage::TransferSource | TextureUsage::TransferDestination |
                               TextureUsage::Sampled | TextureUsage::Storage | TextureUsage::ColorAttachment |
                               TextureUsage::DepthStencilAttachment;
    EXPECT_TRUE(validTextureUsage(usage));
    EXPECT_EQ(textureHalUsage(usage), VERNON_IMAGE_TRANSFER_SOURCE | VERNON_IMAGE_TRANSFER_DESTINATION |
                                          VERNON_IMAGE_SAMPLED | VERNON_IMAGE_STORAGE | VERNON_IMAGE_COLOR_ATTACHMENT |
                                          VERNON_IMAGE_DEPTH_STENCIL_ATTACHMENT);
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

TEST(BackendRuntimeTest, ResidentStorageOwnsTextureLifetimeAndRejectsStaleHandles) {
    constexpr int test_window_size = 64;
    backend::Runtime::shutdown();
    MainWindow window("BackendRuntimeHalTextureTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());

    ResidentTextureStorage &storage = defaultResidentStorage();
    TextureCreateInfo info;
    info.extent = {2, 2, 1};
    std::array<u8, 16> pixels{};
    TextureUpload upload;
    upload.size = info.extent;
    upload.data = pixels.data();

    auto first = storage.create(info, {}, {&upload, 1}, false);
    ASSERT_TRUE(first);
    const StorageTextureHandle stale = first.unwrap();
    EXPECT_TRUE(storage.deviceHandle(stale));
    EXPECT_TRUE(storage.valid(stale));
    storage.release(stale);
    storage.flush();
    EXPECT_FALSE(storage.valid(stale));
    EXPECT_FALSE(storage.deviceHandle(stale));

    auto second = storage.create(info, {}, {&upload, 1}, false);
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

    ResidentTextureStorage storage(backend::Runtime::halDevice());
    TextureCreateInfo info;
    info.extent = {2, 2, 1};
    info.usage = info.usage | TextureUsage::TransferSource;
    info.mip_levels = 2;
    std::array<u8, 20> pixels{};
    std::array<TextureUpload, 2> uploads;
    uploads[0].size = {2, 2, 1};
    uploads[0].data = pixels.data();
    uploads[1].mip_level = 1;
    uploads[1].data = pixels.data() + 16;
    const TextureUploads upload_batch{uploads.data(), uploads.size()};

    auto first = storage.create(info, {}, upload_batch, false);
    ASSERT_TRUE(first);
    const StorageTextureHandle stale = first.unwrap();
    auto live_handle = storage.deviceHandle(stale);
    ASSERT_TRUE(live_handle);
    storage.release(stale);
    EXPECT_FALSE(storage.valid(stale));
    EXPECT_TRUE(readsTexel(live_handle.unwrap()));

    auto second = storage.create(info, {}, upload_batch, false);
    ASSERT_TRUE(second);
    EXPECT_EQ(second.unwrap().index, stale.index);
    EXPECT_NE(second.unwrap().generation, stale.generation);
    storage.flush();
    storage.release(second.unwrap());
    storage.flush();
    window.destroy();
}

TEST(TextureStorageTest, VirtualStorageFailsExplicitlyByDimension) {
    VirtualTextureStorage storage;
    auto two_dimensional = storage.create(textureCreateInfo(Texture2DDescriptor{}), {}, {}, false);
    ASSERT_FALSE(two_dimensional);
    EXPECT_NE(two_dimensional.unwrap_err().find("Unsupported:"), std::string::npos);

    for (const TextureCreateInfo &info :
         {textureCreateInfo(Texture3DDescriptor{}), textureCreateInfo(TextureCubeMapDescriptor{}),
          textureCreateInfo(Texture2DArrayDescriptor{}), textureCreateInfo(TextureCubeArrayDescriptor{})}) {
        auto created = storage.create(info, {}, {}, false);
        ASSERT_FALSE(created);
        EXPECT_NE(created.unwrap_err().find("UnsupportedDimension"), std::string::npos);
    }
}

TEST(TextureStorageTest, ImportedStorageTracksTheAdoptedImageWithoutOwningIt) {
    constexpr int test_window_size = 64;
    backend::Runtime::shutdown();
    MainWindow window("TextureImportedTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());

    ResidentTextureStorage owner(backend::Runtime::halDevice());
    Texture2DDescriptor descriptor;
    descriptor.size = {2, 2};
    descriptor.usage = descriptor.usage | TextureUsage::TransferSource;
    Texture2D owned;
    auto created = owned.createTexture(owner, descriptor, {});
    ASSERT_TRUE(created) << created.unwrap_err();
    const DeviceTextureHandle image = owned.deviceHandle().unwrap();
    const DeviceTextureViewHandle view = owned.deviceViewHandle().unwrap();

    ImportedTextureStorage imported;
    EXPECT_FALSE(imported.create(textureCreateInfo(descriptor), {}, {}, false));
    auto first = imported.adopt(image, view);
    ASSERT_TRUE(first);
    const StorageTextureHandle stale = first.unwrap();
    EXPECT_TRUE(imported.valid(stale));
    EXPECT_EQ(imported.deviceHandle(stale).unwrap(), image);
    EXPECT_FALSE(imported.upload(stale, {}));
    EXPECT_EQ(imported.activeResourceCount(), 1U);
    EXPECT_TRUE(imported.validate());
    imported.release(stale);
    EXPECT_TRUE(imported.validate());
    EXPECT_FALSE(imported.valid(stale));
    EXPECT_EQ(imported.activeResourceCount(), 0U);
    EXPECT_TRUE(readsTexel(image));

    Texture2D adopted;
    ASSERT_TRUE(adopted.adoptTexture(imported, descriptor, image, view));
    ASSERT_TRUE(adopted.valid());
    std::array<u8, 4> pixel{};
    Texture2DUploadDescriptor upload;
    upload.size = {1, 1};
    upload.data = pixel.data();
    EXPECT_FALSE(adopted.uploadTexture({&upload, 1}));
    EXPECT_FALSE(imported.adopt(image, nullptr));

    // The owner releases its image only after the imported allocation is released.
    adopted.releaseTexture();
    EXPECT_TRUE(imported.validate());
    EXPECT_EQ(imported.activeResourceCount(), 0U);
    owned.releaseTexture();
    owner.flush();
    window.destroy();
}

TEST(TextureValueTest, UploadWritesOnlyItsRegionOfAnExistingTexture) {
    constexpr int test_window_size = 64;
    backend::Runtime::shutdown();
    MainWindow window("TextureRegionUploadTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());

    ResidentTextureStorage storage(backend::Runtime::halDevice());
    Texture2DDescriptor descriptor;
    descriptor.size = {2, 2};
    descriptor.usage = descriptor.usage | TextureUsage::TransferSource;
    std::array<u8, 16> black{};
    Texture2DUploadDescriptor full;
    full.size = descriptor.size;
    full.data = black.data();
    Texture2D texture;
    ASSERT_TRUE(texture.createTexture(storage, descriptor, {&full, 1}));

    constexpr std::array<u8, 4> red{255, 0, 0, 255};
    Texture2DUploadDescriptor region;
    region.offset = {1, 0};
    region.size = {1, 1};
    region.data = red.data();
    ASSERT_TRUE(texture.uploadTexture({&region, 1}));

    auto captured = captureTexture(texture);
    ASSERT_TRUE(captured) << captured.unwrap_err();
    const cv::Mat &bgra = captured.unwrap();
    EXPECT_EQ(bgra.at<cv::Vec4b>(0, 1), cv::Vec4b(0, 0, 255, 255));
    EXPECT_EQ(bgra.at<cv::Vec4b>(0, 0), cv::Vec4b(0, 0, 0, 0));
    EXPECT_EQ(bgra.at<cv::Vec4b>(1, 1), cv::Vec4b(0, 0, 0, 0));

    region.offset = {2, 0};
    EXPECT_FALSE(texture.uploadTexture({&region, 1}));
    texture.releaseTexture();
    EXPECT_FALSE(texture.uploadTexture({&region, 1}));
    window.destroy();
}

TEST(TextureValueTest, CaptureShowsTwoChannelTexturesAsRedAndGreen) {
    backend::Runtime::shutdown();
    MainWindow window("TextureTwoChannelCaptureTest", 64, 64, 0);
    ASSERT_TRUE(backend::Runtime::initialized());

    ResidentTextureStorage storage(backend::Runtime::halDevice());
    Texture2DDescriptor descriptor;
    descriptor.size = {2, 1};
    descriptor.format = TextureFormat::RG8UNorm;
    descriptor.usage = descriptor.usage | TextureUsage::TransferSource;
    constexpr std::array<u8, 4> red_then_green{255, 0, 0, 255};
    Texture2DUploadDescriptor upload;
    upload.size = descriptor.size;
    upload.data = red_then_green.data();
    upload.data_format = TextureDataFormat::RG;
    Texture2D texture;
    auto created = texture.createTexture(storage, descriptor, {&upload, 1});
    ASSERT_TRUE(created) << created.unwrap_err();

    auto captured = captureTexture(texture);
    ASSERT_TRUE(captured) << captured.unwrap_err();
    EXPECT_EQ(captured.unwrap().at<cv::Vec4b>(0, 0), cv::Vec4b(0, 0, 255, 255));
    EXPECT_EQ(captured.unwrap().at<cv::Vec4b>(0, 1), cv::Vec4b(0, 255, 0, 255));
    texture.releaseTexture();
    window.destroy();
}

TEST(TextureCreateInfoTest, ShapeRulesFollowDimension) {
    static_assert(validTextureShape(TextureDimension::Texture2D, {4, 2, 1}, 1));
    static_assert(!validTextureShape(TextureDimension::Texture2D, {4, 2, 1}, 2));
    static_assert(validTextureShape(TextureDimension::Texture3D, {4, 2, 3}, 1));
    static_assert(!validTextureShape(TextureDimension::Texture3D, {4, 2, 3}, 2));
    static_assert(validTextureShape(TextureDimension::Cube, {4, 4, 1}, 6));
    static_assert(!validTextureShape(TextureDimension::Cube, {4, 2, 1}, 6));
    static_assert(!validTextureShape(TextureDimension::Cube, {4, 4, 1}, 12));
    static_assert(validTextureShape(TextureDimension::Texture2DArray, {4, 2, 1}, 3));
    static_assert(!validTextureShape(TextureDimension::Texture2DArray, {4, 2, 2}, 3));
    static_assert(validTextureShape(TextureDimension::CubeArray, {4, 4, 1}, 12));
    static_assert(!validTextureShape(TextureDimension::CubeArray, {4, 4, 1}, 7));
    static_assert(!validTextureShape(TextureDimension::Count, {4, 4, 1}, 1));

    static_assert(textureCreateInfo(TextureCubeArrayDescriptor{4, 2}).array_layers == 12);
    static_assert(textureCreateInfo(Texture2DArrayDescriptor{{4, 2}, 5}).array_layers == 5);
    static_assert(!validTextureDescriptor(TextureCubeArrayDescriptor{4, 0}));
    static_assert(!validTextureDescriptor(TextureCubeArrayDescriptor{4, std::numeric_limits<u32>::max()}));
    static_assert(!validTextureDescriptor(Texture2DArrayDescriptor{{4, 2}, 0}));
    EXPECT_EQ(textureCreateInfo(TextureCubeMapDescriptor{{8}}).extent, (std::array<u32, 3>{8, 8, 1}));

    constexpr Texture2DArrayUploadDescriptor layer_upload{0, 3, TextureAspect::Color, {1, 2}, {3, 4}};
    static_assert(textureUpload(layer_upload).array_layer == 3);
    EXPECT_EQ(textureUpload(layer_upload).offset, (std::array<u32, 3>{1, 2, 0}));
    EXPECT_EQ(textureUpload(layer_upload).size, (std::array<u32, 3>{3, 4, 1}));

    constexpr SamplerDescriptor2D sampler{{SamplerAddressMode::ClampToEdge, SamplerAddressMode::MirroredRepeat}};
    EXPECT_EQ(samplerDescriptor3D(sampler).address_modes,
              (std::array<SamplerAddressMode, 3>{SamplerAddressMode::ClampToEdge, SamplerAddressMode::MirroredRepeat,
                                                 SamplerAddressMode::Repeat}));
    static_assert(TextureCubeArray::defaultTextureSampler().address_modes[2] == SamplerAddressMode::ClampToEdge);
    static_assert(Texture2DArray::defaultTextureSampler().address_modes[0] == SamplerAddressMode::Repeat);

    static_assert(programTextureDimension(TextureDimension::Texture2DArray) == VERNON_TEXTURE_2D_ARRAY);
    static_assert(programTextureDimension(TextureDimension::CubeArray) == VERNON_TEXTURE_CUBE_ARRAY);
    for (usize index = 0; index < static_cast<usize>(TextureDimension::Count); ++index) {
        const auto dimension = static_cast<TextureDimension>(index);
        EXPECT_EQ(textureHalDimension(dimension).unwrap(), programTextureDimension(dimension));
    }
}

TEST(TextureValueTest, CopiesShareAllocationAndRecreateDetachesOneValue) {
    constexpr int test_window_size = 64;
    backend::Runtime::shutdown();
    MainWindow window("TextureValueCopyTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());

    ResidentTextureStorage storage(backend::Runtime::halDevice());
    Texture2DDescriptor descriptor;
    descriptor.size = {1, 1};
    std::array<u8, 4> pixels{};
    Texture2DUploadDescriptor upload;
    upload.size = descriptor.size;
    upload.data = pixels.data();

    Texture2D first;
    ASSERT_TRUE(first.createTexture(storage, descriptor, {&upload, 1}));
    Texture2D copy = first;
    EXPECT_TRUE(first.deviceHandle().unwrap() == copy.deviceHandle().unwrap());

    ASSERT_TRUE(first.createTexture(storage, descriptor, {&upload, 1}));
    const DeviceTextureHandle detached = copy.deviceHandle().unwrap();
    EXPECT_TRUE(first.deviceHandle().unwrap() != detached);
    copy.releaseTexture();
    storage.flush();
    EXPECT_EQ(storage.activeResourceCount(), 1U);
    window.destroy();
}

TEST(TextureValueTest, CreationPreservesTextureAndDefaultSamplerDescriptors) {
    constexpr int test_window_size = 64;
    backend::Runtime::shutdown();
    MainWindow window("TextureValueDescriptorTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());

    ResidentTextureStorage storage(backend::Runtime::halDevice());
    Texture2DDescriptor descriptor;
    descriptor.size = {4, 6};
    descriptor.format = TextureFormat::RGBA8SRGB;
    SamplerDescriptor2D sampler;
    sampler.address_modes = {SamplerAddressMode::ClampToEdge, SamplerAddressMode::MirroredRepeat};
    sampler.min_filter = SamplerFilter::Nearest;
    sampler.mag_filter = SamplerFilter::Nearest;
    sampler.mipmap_mode = SamplerMipmapMode::Nearest;

    Texture2D texture;
    auto created = texture.createTexture(storage, descriptor, {}, sampler);
    ASSERT_TRUE(created) << created.unwrap_err();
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

    ResidentTextureStorage storage(backend::Runtime::halDevice());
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

    ResidentTextureStorage storage(backend::Runtime::halDevice());
    TextureCreateInfo info;
    info.format = static_cast<TextureFormat>(255);

    auto created = storage.create(info, {}, {}, false);
    ASSERT_FALSE(created);
    EXPECT_NE(created.unwrap_err().find("invalid"), std::string::npos);
    window.destroy();
}

TEST(TextureStorageTest, ResidentCubeTexturePreservesFaceLayers) {
    constexpr int test_window_size = 64;
    backend::Runtime::shutdown();
    MainWindow window("TextureCubeTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());

    ResidentTextureStorage storage(backend::Runtime::halDevice());
    const TextureCreateInfo info = textureCreateInfo(TextureCubeMapDescriptor{});

    std::array<std::array<u8, 4>, texture_cube_face_count> face_pixels{};
    std::array<TextureUpload, texture_cube_face_count> uploads;
    for (usize face = 0; face < uploads.size(); ++face) {
        uploads[face].array_layer = static_cast<u32>(face);
        uploads[face].data = face_pixels[face].data();
    }
    auto created = storage.create(info, {}, {uploads.data(), uploads.size()}, false);
    ASSERT_TRUE(created);
    EXPECT_TRUE(storage.valid(created.unwrap()));

    TextureUpload out_of_range = uploads[0];
    out_of_range.array_layer = texture_cube_face_count;
    EXPECT_FALSE(storage.create(info, {}, {&out_of_range, 1}, false));
    window.destroy();
}

TEST(TextureValueTest, LayeredTexturesUploadEveryLayerAndBindTheirDimension) {
    constexpr int test_window_size = 64;
    backend::Runtime::shutdown();
    MainWindow window("TextureLayeredTest", test_window_size, test_window_size, 0);
    ASSERT_TRUE(backend::Runtime::initialized());

    ResidentTextureStorage storage(backend::Runtime::halDevice());
    constexpr u32 layer_count = 3;
    std::array<std::array<u8, 16>, layer_count> layer_pixels{};
    std::array<Texture2DArrayUploadDescriptor, layer_count> layer_uploads;
    for (u32 layer = 0; layer < layer_count; ++layer) {
        layer_pixels[layer].fill(static_cast<u8>(layer * 40));
        layer_uploads[layer].array_layer = layer;
        layer_uploads[layer].size = {2, 2};
        layer_uploads[layer].data = layer_pixels[layer].data();
    }
    Texture2DArray layers;
    ASSERT_TRUE(layers.createTexture(storage, Texture2DArrayDescriptor{{2, 2}, layer_count},
                                     {layer_uploads.data(), layer_uploads.size()}));
    EXPECT_EQ(layers.dimension(), TextureDimension::Texture2DArray);
    auto layers_binding = programImageBinding(layers);
    ASSERT_TRUE(layers_binding);
    EXPECT_EQ(layers_binding.unwrap().dimension, VERNON_TEXTURE_2D_ARRAY);

    constexpr u32 cube_count = 2;
    constexpr usize face_count = cube_count * texture_cube_face_count;
    std::array<std::array<u8, 4>, face_count> face_pixels{};
    std::array<TextureCubeArrayUploadDescriptor, face_count> face_uploads;
    for (usize layer = 0; layer < face_count; ++layer) {
        face_uploads[layer].array_layer = static_cast<u32>(layer);
        face_uploads[layer].data = face_pixels[layer].data();
    }
    TextureCubeArray cubes;
    ASSERT_TRUE(cubes.createTexture(storage, TextureCubeArrayDescriptor{1, cube_count},
                                    {face_uploads.data(), face_uploads.size()}));
    EXPECT_EQ(cubes.defaultSampler(), TextureCubeArray::defaultTextureSampler());
    auto cubes_binding = programImageBinding(cubes);
    ASSERT_TRUE(cubes_binding);
    EXPECT_EQ(cubes_binding.unwrap().dimension, VERNON_TEXTURE_CUBE_ARRAY);

    TextureCubeArrayUploadDescriptor past_last_cube = face_uploads[0];
    past_last_cube.array_layer = static_cast<u32>(face_count);
    TextureCubeArray rejected;
    EXPECT_FALSE(rejected.createTexture(storage, TextureCubeArrayDescriptor{1, cube_count}, {&past_last_cube, 1}));
    EXPECT_FALSE(rejected.valid());
    window.destroy();
}

} // namespace
} // namespace vernon::render

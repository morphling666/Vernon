#include "env.h"
#include "render/asset/texture/cubemap_asset.h"
#include "render/asset/texture/texture_asset.h"
#include "render/asset/texture/texture_asset_manager.h"

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>

#include <chrono>
#include <fstream>

namespace vernon::render {
namespace {

class TemporaryAssetRoot {
public:
    TemporaryAssetRoot() {
        const auto suffix = std::chrono::steady_clock::now().time_since_epoch().count();
        path = std::filesystem::temp_directory_path() / ("vernon_texture_asset_" + std::to_string(suffix));
        std::filesystem::create_directories(path);
    }
    ~TemporaryAssetRoot() { std::filesystem::remove_all(path); }

    std::filesystem::path writeImage(const std::string &name = "source.png") const {
        cv::Mat image(2, 4, CV_8UC3);
        for (int row = 0; row < image.rows; ++row) {
            for (int column = 0; column < image.cols; ++column) {
                image.at<cv::Vec3b>(row, column) =
                    cv::Vec3b(static_cast<std::uint8_t>(row * 40), static_cast<std::uint8_t>(column * 30), 200);
            }
        }
        const auto image_path = path / name;
        EXPECT_TRUE(cv::imwrite(image_path.string(), image));
        return image_path;
    }

    std::filesystem::path writeManifest(const std::string &id = "textures/source",
                                        const std::string &name = "source.texture.json",
                                        bool generate_mips = true) const {
        nlohmann::json json = {
            {"schema_version", 2},
            {"type", "texture"},
            {"id", id},
            {"source", "source.png"},
            {"import", {{"color_space", "srgb"}, {"flip_y", false}, {"generate_mips", generate_mips}}},
            {"sampler",
             {{"address_u", "repeat"},
              {"address_v", "clamp_to_edge"},
              {"min_filter", "linear"},
              {"mag_filter", "linear"},
              {"mipmap_mode", "linear"}}},
        };
        const auto manifest_path = path / name;
        std::ofstream output(manifest_path);
        output << json.dump(2);
        return manifest_path;
    }

    std::filesystem::path path;
};

TEST(TextureAssetTest, CompilesAndReadsDeterministicMipCache) {
    TemporaryAssetRoot root;
    root.writeImage();
    const auto manifest = root.writeManifest();

    auto descriptor_result = parseTexture2DManifest(manifest, root.path);
    ASSERT_TRUE(descriptor_result) << descriptor_result.unwrap_err();
    auto descriptor = std::move(descriptor_result).unwrap();
    EXPECT_EQ(descriptor.id, "textures/source");
    EXPECT_EQ(descriptor.color_space, TextureColorSpace::SRGB);
    EXPECT_EQ(descriptor.streaming, TextureStreaming::Auto);

    Texture2DCompiler compiler;
    auto compiled_result = compiler.compile(descriptor);
    ASSERT_TRUE(compiled_result) << compiled_result.unwrap_err();
    auto compiled = std::move(compiled_result).unwrap();
    ASSERT_EQ(compiled.mips.size(), 3);
    EXPECT_EQ(compiled.descriptor.format, render::TextureFormat::RGBA8SRGB);
    EXPECT_EQ(compiled.mips[0].width, 4);
    EXPECT_EQ(compiled.mips[0].height, 2);
    EXPECT_EQ(compiled.mips[1].width, 2);
    EXPECT_EQ(compiled.mips[1].height, 1);
    EXPECT_EQ(compiled.mips[2].width, 1);
    EXPECT_EQ(compiled.mips[2].height, 1);

    const auto cache_path = texture2DCachePath(root.path, compiled.content_hash);
    auto write_result = compiler.writeCache(compiled, cache_path);
    ASSERT_TRUE(write_result) << write_result.unwrap_err();
    auto loaded_result = compiler.readCache(cache_path, compiled.content_hash);
    ASSERT_TRUE(loaded_result) << loaded_result.unwrap_err();
    const auto loaded = std::move(loaded_result).unwrap();
    EXPECT_EQ(loaded.content_hash, compiled.content_hash);
    EXPECT_EQ(loaded.mips[0].pixels, compiled.mips[0].pixels);
}

TEST(TextureAssetTest, ManifestSerializationIsReadableAndBinaryPackable) {
    TemporaryAssetRoot root;
    root.writeImage();
    auto descriptor_result = parseTexture2DManifest(root.writeManifest(), root.path);
    ASSERT_TRUE(descriptor_result);
    const Texture2DAssetDescriptor descriptor = std::move(descriptor_result).unwrap();

    nlohmann::json root_json;
    vernon::serialize(root_json, "texture", descriptor);
    auto &json = root_json.at("texture");
    EXPECT_EQ(json.at("source"), "source.png");
    EXPECT_EQ(json.at("sampler").at("address_v"), "clamp_to_edge");

    Texture2DAssetDescriptor json_roundtrip;
    vernon::deserialize(root_json, "texture", json_roundtrip);
    EXPECT_EQ(json_roundtrip.id, descriptor.id);
    EXPECT_EQ(json_roundtrip.source, descriptor.source);
    EXPECT_EQ(json_roundtrip.default_sampler, descriptor.default_sampler);

    BinarySerializer serializer;
    serializer << descriptor;
    BinaryDeserializer deserializer(serializer.str());
    Texture2DAssetDescriptor binary_roundtrip;
    deserializer >> binary_roundtrip;
    EXPECT_EQ(binary_roundtrip.id, descriptor.id);
    EXPECT_EQ(binary_roundtrip.source, descriptor.source);
    EXPECT_EQ(binary_roundtrip.default_sampler, descriptor.default_sampler);
}

TEST(TextureAssetTest, CacheHitDoesNotDecodeSourceAgain) {
    TemporaryAssetRoot root;
    root.writeImage();
    const auto manifest = root.writeManifest();
    auto descriptor_result = parseTexture2DManifest(manifest, root.path);
    ASSERT_TRUE(descriptor_result);
    const auto descriptor = std::move(descriptor_result).unwrap();

    Texture2DCompiler compiler;
    Texture2DCompiler::resetDecodeInvocationCount();
    auto first = compiler.loadOrCompile(descriptor);
    ASSERT_TRUE(first) << first.unwrap_err();
    EXPECT_EQ(Texture2DCompiler::decodeInvocationCount(), 1);
    auto second = compiler.loadOrCompile(descriptor, false);
    ASSERT_TRUE(second) << second.unwrap_err();
    EXPECT_EQ(Texture2DCompiler::decodeInvocationCount(), 1);
}

TEST(TextureAssetTest, RegistryRejectsDuplicatesAndManagerDeduplicatesCpuData) {
    TemporaryAssetRoot root;
    root.writeImage();
    const auto first_manifest = root.writeManifest();
    const auto duplicate_manifest = root.writeManifest("textures/source", "duplicate.texture.json");

    auto registry = std::make_shared<Texture2DAssetRegistry>(root.path);
    EXPECT_TRUE(registry->registerManifest(first_manifest));
    auto duplicate = registry->registerManifest(duplicate_manifest);
    EXPECT_FALSE(duplicate);
    EXPECT_NE(duplicate.unwrap_err().find("Duplicate"), std::string::npos);
    EXPECT_TRUE(registry->validate());

    Texture2DAssetManager manager(registry);
    auto first = manager.loadCpu("textures/source");
    auto second = manager.loadCpu("textures/source", false);
    ASSERT_TRUE(first);
    ASSERT_TRUE(second);
    EXPECT_EQ(first.unwrap().get(), second.unwrap().get());
    EXPECT_TRUE(manager.validate());
}

TEST(TextureAssetTest, ContentHashChangesWithSourceAndImportSettings) {
    TemporaryAssetRoot root;
    const auto source = root.writeImage();
    const auto manifest = root.writeManifest();
    auto first_result = parseTexture2DManifest(manifest, root.path);
    ASSERT_TRUE(first_result);
    auto first = std::move(first_result).unwrap();
    const auto first_hash = texture2DContentHash(first);

    first.flip_y = true;
    EXPECT_NE(texture2DContentHash(first), first_hash);
    first.flip_y = false;
    std::ofstream append(source, std::ios::binary | std::ios::app);
    append.put('\0');
    append.close();
    EXPECT_NE(texture2DContentHash(first), first_hash);
}

TEST(TextureAssetTest, RejectsEscapingSourceAndCorruptCaches) {
    TemporaryAssetRoot root;
    root.writeImage();
    auto manifest = root.writeManifest();
    {
        nlohmann::json escaping = {
            {"schema_version", 2},
            {"type", "texture"},
            {"id", "textures/bad"},
            {"source", "../outside.png"},
        };
        std::ofstream output(manifest);
        output << escaping.dump();
    }
    EXPECT_FALSE(parseTexture2DManifest(manifest, root.path));

    root.writeManifest();
    auto descriptor_result = parseTexture2DManifest(manifest, root.path);
    ASSERT_TRUE(descriptor_result);
    Texture2DCompiler compiler;
    auto compiled_result = compiler.compile(descriptor_result.unwrap());
    ASSERT_TRUE(compiled_result);
    auto compiled = std::move(compiled_result).unwrap();
    const auto cache_path = texture2DCachePath(root.path, compiled.content_hash);
    ASSERT_TRUE(compiler.writeCache(compiled, cache_path));

    auto bytes = [&]() {
        std::ifstream input(cache_path, std::ios::binary);
        return std::vector<std::uint8_t>((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    }();
    bytes[0] = 'X';
    {
        std::ofstream output(cache_path, std::ios::binary | std::ios::trunc);
        output.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    }
    EXPECT_FALSE(compiler.readCache(cache_path));

    bytes.resize(20);
    {
        std::ofstream output(cache_path, std::ios::binary | std::ios::trunc);
        output.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    }
    EXPECT_FALSE(compiler.readCache(cache_path));
}

TEST(TextureAssetTest, LoadsImportedPilotTexture) {
    const std::filesystem::path asset_root = std::filesystem::path(vernon_base_dir) / "assets" / "builtin";
    const auto manifest = asset_root / "textures" / "landscape" / "grass" / "grass.texture.json";
    ASSERT_TRUE(std::filesystem::is_regular_file(manifest));

    auto registry = std::make_shared<Texture2DAssetRegistry>(asset_root);
    auto register_result = registry->registerManifest(manifest);
    ASSERT_TRUE(register_result) << register_result.unwrap_err();
    Texture2DAssetManager manager(registry);
    auto texture_result = manager.loadCpu("textures/landscape/grass");
    ASSERT_TRUE(texture_result) << texture_result.unwrap_err();
    EXPECT_FALSE(texture_result.unwrap()->mips.empty());
    EXPECT_GT(texture_result.unwrap()->mips.front().width, 0);
    EXPECT_GT(texture_result.unwrap()->mips.front().height, 0);
}

TEST(TextureAssetTest, CompilesAndReadsCubeMapCache) {
    TemporaryAssetRoot root;
    constexpr std::array<const char *, cubemap_face_count> face_names = {
        "positive_x", "negative_x", "positive_y", "negative_y", "positive_z", "negative_z",
    };
    constexpr int face_color_step = 20;
    constexpr int green = 40;
    constexpr int red = 200;
    nlohmann::json sources;
    int face_index = 0;
    for (const char *face_name : face_names) {
        const std::string filename = std::string(face_name) + ".png";
        cv::Mat image(4, 4, CV_8UC3, cv::Scalar(face_index * face_color_step, green, red));
        ASSERT_TRUE(cv::imwrite((root.path / filename).string(), image));
        sources[face_name] = filename;
        ++face_index;
    }
    const auto manifest_path = root.path / "sky.cubemap.json";
    std::ofstream manifest(manifest_path);
    manifest << nlohmann::json{
        {"schema_version", 2},
        {"type", "cubemap"},
        {"id", "cubemaps/sky"},
        {"sources", sources},
        {"import", {{"color_space", "srgb"}, {"generate_mips", true}}},
    }.dump(2);
    manifest.close();

    auto descriptor = parseCubeMapManifest(manifest_path, root.path);
    ASSERT_TRUE(descriptor) << descriptor.unwrap_err();
    CubeMapCompiler compiler;
    auto compiled = compiler.compile(descriptor.unwrap());
    ASSERT_TRUE(compiled) << compiled.unwrap_err();
    ASSERT_EQ(compiled.unwrap().mips.size(), 3);
    EXPECT_EQ(compiled.unwrap().mips.front().size, 4);
    for (const auto &pixels : compiled.unwrap().mips.front().faces) {
        EXPECT_EQ(pixels.size(), 4U * 4U * 4U);
    }

    const auto cache_path = cubeMapCachePath(root.path, compiled.unwrap().content_hash);
    ASSERT_TRUE(compiler.writeCache(compiled.unwrap(), cache_path));
    auto loaded = compiler.readCache(cache_path, compiled.unwrap().content_hash);
    ASSERT_TRUE(loaded) << loaded.unwrap_err();
    EXPECT_EQ(loaded.unwrap().mips.size(), compiled.unwrap().mips.size());
}

} // namespace
} // namespace vernon::render

#include "env.h"
#include "render/image.h"
#include "render/texture/asset/texture_artifact.h"
#include "render/texture/asset/texture_compiler.h"
#include "render/texture/asset/texture_cook.h"

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>

namespace vernon::render {
namespace {

constexpr std::array<const char *, texture_cube_face_count> face_keys = {"positive_x", "negative_x", "positive_y",
                                                                         "negative_y", "positive_z", "negative_z"};

class TemporaryAssetRoot {
public:
    TemporaryAssetRoot() {
        static std::atomic<u64> counter{0};
        const auto suffix = std::chrono::steady_clock::now().time_since_epoch().count();
        path = std::filesystem::temp_directory_path() /
               ("vernon_texture_asset_" + std::to_string(suffix) + "_" + std::to_string(counter++));
        std::filesystem::create_directories(path);
    }
    TemporaryAssetRoot(const TemporaryAssetRoot &) = delete;
    TemporaryAssetRoot &operator=(const TemporaryAssetRoot &) = delete;
    TemporaryAssetRoot(TemporaryAssetRoot &&) = delete;
    TemporaryAssetRoot &operator=(TemporaryAssetRoot &&) = delete;
    ~TemporaryAssetRoot() { std::filesystem::remove_all(path); }

    void writeImage(const std::string &name, const Image &image) const {
        std::filesystem::create_directories((path / name).parent_path());
        const auto written = writePng(path / name, image);
        EXPECT_TRUE(written) << name << ": " << written.unwrap_err();
    }

    /// A 4x2 gradient whose blue channel is `blue`.
    void writeGradient(const std::string &name = "source.png", int blue = 200) const {
        Image image = Image::createU8(4, 2, 3);
        for (u32 row = 0; row < image.height(); ++row) {
            for (u32 column = 0; column < image.width(); ++column) {
                image.setU8<3>(row, column,
                               {static_cast<u8>(row * 40), static_cast<u8>(column * 30), static_cast<u8>(blue)});
            }
        }
        writeImage(name, image);
    }

    std::filesystem::path writeJson(const std::string &name, const nlohmann::json &json) const {
        const auto file = path / name;
        std::filesystem::create_directories(file.parent_path());
        std::ofstream(file, std::ios::trunc) << json.dump(2);
        return file;
    }

    std::filesystem::path write2D(const std::string &id = "textures/source",
                                  const std::string &name = "source.texture.json") const {
        return writeJson(name, {{"schema_version", texture_manifest_version},
                                {"type", "texture"},
                                {"id", id},
                                {"source", "source.png"},
                                {"sampler", {{"address_u", "repeat"}, {"address_v", "clamp_to_edge"}}}});
    }

    std::vector<std::filesystem::path> files() const {
        std::vector<std::filesystem::path> result;
        for (const auto &entry : std::filesystem::recursive_directory_iterator(path)) {
            if (entry.is_regular_file()) {
                result.push_back(entry.path().lexically_relative(path));
            }
        }
        std::sort(result.begin(), result.end());
        return result;
    }

    std::filesystem::path path;
};

nlohmann::json manifest(const std::string &id, const std::string &dimension, const std::string &usage) {
    return {{"schema_version", texture_manifest_version},
            {"type", "texture"},
            {"id", id},
            {"dimension", dimension},
            {"usage", usage}};
}

Image solid(u32 size, std::array<u8, 3> rgb) { return Image::createU8(size, size, rgb); }

Result<TextureAssetData, std::string> compileManifest(const TemporaryAssetRoot &root,
                                                      const std::filesystem::path &file) {
    auto descriptor = parseTextureManifest(file, root.path);
    if (!descriptor) {
        return Err(std::move(descriptor).unwrap_err());
    }
    return TextureCompiler{}.compile(descriptor.unwrap());
}

const TextureSubresource &subresource(const TextureAssetData &data, u32 mip, u32 layer) {
    const auto found = std::find_if(data.subresources.begin(), data.subresources.end(), [&](const auto &entry) {
        return entry.mip_level == mip && entry.array_layer == layer;
    });
    EXPECT_NE(found, data.subresources.end());
    return *found;
}

std::array<u8, 4> rgba8(const TextureAssetData &data, u32 mip, u32 layer, u32 x, u32 y) {
    const TextureSubresource &region = subresource(data, mip, layer);
    std::array<u8, 4> texel{};
    std::memcpy(texel.data(), data.payload.data() + region.offset + (static_cast<u64>(y) * region.extent[0] + x) * 4,
                4);
    return texel;
}

usize countArtifacts(const std::filesystem::path &directory) {
    if (!std::filesystem::is_directory(directory / "artifacts")) {
        return 0;
    }
    usize count = 0;
    for (const auto &entry : std::filesystem::directory_iterator(directory / "artifacts")) {
        const std::string name = entry.path().filename().string();
        count += name.size() > texture_artifact_extension.size() &&
                         name.compare(name.size() - texture_artifact_extension.size(),
                                      texture_artifact_extension.size(), texture_artifact_extension) == 0
                     ? 1
                     : 0;
    }
    return count;
}

TEST(TextureAssetTest, Compiles2DMipsAndRoundTripsTheArtifact) {
    TemporaryAssetRoot root;
    root.writeGradient();
    auto descriptor = parseTextureManifest(root.write2D(), root.path);
    ASSERT_TRUE(descriptor) << descriptor.unwrap_err();
    EXPECT_EQ(descriptor.unwrap().dimension, TextureDimension::Texture2D);
    EXPECT_EQ(descriptor.unwrap().content, TextureContent::Color);
    EXPECT_EQ(descriptor.unwrap().streaming, TextureStreaming::Auto);
    EXPECT_EQ(descriptor.unwrap().sampler.address_modes[1], SamplerAddressMode::ClampToEdge);

    auto compiled = TextureCompiler{}.compile(descriptor.unwrap());
    ASSERT_TRUE(compiled) << compiled.unwrap_err();
    const TextureAssetData &data = compiled.unwrap();
    EXPECT_EQ(data.info.format, TextureFormat::RGBA8SRGB);
    EXPECT_EQ(data.info.mip_levels, 3U);
    EXPECT_EQ(data.subresources.size(), 3U);
    EXPECT_EQ(subresource(data, 1, 0).extent, (std::array<u32, 3>{2, 1, 1}));
    EXPECT_EQ(subresource(data, 2, 0).extent, (std::array<u32, 3>{1, 1, 1}));
    EXPECT_EQ(data.content_hash, textureContentHash(descriptor.unwrap()));
    EXPECT_EQ(rgba8(data, 0, 0, 3, 1), (std::array<u8, 4>{40, 90, 200, 255}));
    EXPECT_EQ(data.uploads().size(), 3U);

    const auto artifact = root.path / "artifacts" / "source.cooked.vtex";
    ASSERT_TRUE(writeTextureArtifact(data, artifact));
    auto header_hash = readTextureArtifactHash(artifact);
    ASSERT_TRUE(header_hash) << header_hash.unwrap_err();
    EXPECT_EQ(header_hash.unwrap(), data.content_hash);
    auto loaded = readTextureArtifact(artifact, data.content_hash);
    ASSERT_TRUE(loaded) << loaded.unwrap_err();
    EXPECT_EQ(loaded.unwrap().payload, data.payload);
    EXPECT_EQ(loaded.unwrap().info.extent, data.info.extent);
    EXPECT_FALSE(readTextureArtifact(artifact, data.content_hash + 1));
}

TEST(TextureAssetTest, ColorMipsAverageLinearLightAndNormalMipsStayUnitLength) {
    TemporaryAssetRoot root;
    Image black_white = Image::createU8(2, 1, 3);
    black_white.setU8<3>(0, 0, {0, 0, 0});
    black_white.setU8<3>(0, 1, {255, 255, 255});
    root.writeImage("color.png", black_white);
    nlohmann::json color = manifest("textures/color", "2d", "color");
    color["source"] = "color.png";
    auto color_data = compileManifest(root, root.writeJson("color.texture.json", color));
    ASSERT_TRUE(color_data) << color_data.unwrap_err();
    const u8 averaged = rgba8(color_data.unwrap(), 1, 0, 0, 0)[0];
    EXPECT_NEAR(averaged, 188, 1) << "sRGB-encoded linear 0.5, not the encoded average 128";

    Image normals = Image::createU8(2, 1, 3);
    normals.setU8<3>(0, 0, {255, 128, 128});
    normals.setU8<3>(0, 1, {128, 128, 255});
    root.writeImage("normal.png", normals);
    nlohmann::json normal = manifest("textures/normal", "2d", "normal");
    normal["source"] = "normal.png";
    auto normal_data = compileManifest(root, root.writeJson("normal.texture.json", normal));
    ASSERT_TRUE(normal_data) << normal_data.unwrap_err();
    EXPECT_EQ(normal_data.unwrap().info.format, TextureFormat::RGBA8UNorm);
    const auto texel = rgba8(normal_data.unwrap(), 1, 0, 0, 0);
    EXPECT_NEAR(texel[0], 218, 2) << "the averaged normal (0.5, 0, 0.5) is renormalized";
    EXPECT_NEAR(texel[2], 218, 2);
}

TEST(TextureAssetTest, UniformColorKeepsItsValueAcrossEveryMipLevel) {
    TemporaryAssetRoot root;
    root.writeImage("gray.png", solid(8, {200, 64, 128}));
    nlohmann::json gray = manifest("textures/gray", "2d", "color");
    gray["source"] = "gray.png";
    auto data = compileManifest(root, root.writeJson("gray.texture.json", gray));
    ASSERT_TRUE(data) << data.unwrap_err();
    ASSERT_EQ(data.unwrap().info.mip_levels, 4U);
    for (u32 mip = 0; mip < data.unwrap().info.mip_levels; ++mip) {
        EXPECT_EQ(rgba8(data.unwrap(), mip, 0, 0, 0), (std::array<u8, 4>{200, 64, 128, 255})) << "mip " << mip;
    }
}

TEST(TextureAssetTest, Compiles2DArrayLayersInManifestOrder) {
    TemporaryAssetRoot root;
    nlohmann::json json = manifest("textures/layers", "2d_array", "linear");
    json["layers"] = nlohmann::json::array();
    for (int layer = 0; layer < 3; ++layer) {
        const std::string name = "layer" + std::to_string(layer) + ".png";
        root.writeImage(name, solid(4, {static_cast<u8>(layer * 100), 0, 0}));
        json["layers"].push_back(name);
    }
    auto data = compileManifest(root, root.writeJson("layers.texture.json", json));
    ASSERT_TRUE(data) << data.unwrap_err();
    EXPECT_EQ(data.unwrap().info.dimension, TextureDimension::Texture2DArray);
    EXPECT_EQ(data.unwrap().info.array_layers, 3U);
    EXPECT_EQ(data.unwrap().info.mip_levels, 3U);
    EXPECT_EQ(data.unwrap().subresources.size(), 9U);
    for (u32 layer = 0; layer < 3; ++layer) {
        EXPECT_EQ(rgba8(data.unwrap(), 2, layer, 0, 0)[0], layer * 100);
    }

    root.writeImage("layer2.png", solid(2, {0, 0, 0}));
    auto mismatched = compileManifest(root, root.writeJson("layers.texture.json", json));
    ASSERT_FALSE(mismatched);
    EXPECT_NE(mismatched.unwrap_err().find("same size"), std::string::npos) << mismatched.unwrap_err();
}

TEST(TextureAssetTest, Compiles3DFromSlicesAtlasesAndLuts) {
    TemporaryAssetRoot root;
    nlohmann::json slices = manifest("textures/volume", "3d", "linear");
    slices["slices"] = nlohmann::json::array();
    for (int slice = 0; slice < 4; ++slice) {
        const std::string name = "slice" + std::to_string(slice) + ".png";
        root.writeImage(name, solid(4, {static_cast<u8>(slice * 80), 0, 0}));
        slices["slices"].push_back(name);
    }
    auto volume = compileManifest(root, root.writeJson("volume.texture.json", slices));
    ASSERT_TRUE(volume) << volume.unwrap_err();
    EXPECT_EQ(volume.unwrap().info.extent, (std::array<u32, 3>{4, 4, 4}));
    EXPECT_EQ(volume.unwrap().info.array_layers, 1U);
    EXPECT_EQ(volume.unwrap().info.mip_levels, 3U);
    EXPECT_EQ(subresource(volume.unwrap(), 1, 0).extent, (std::array<u32, 3>{2, 2, 2}));
    EXPECT_EQ(rgba8(volume.unwrap(), 1, 0, 0, 0)[0], 40) << "depth mips average slice pairs";

    Image atlas = Image::createU8(4, 2, std::array<u8, 3>{0, 0, 0});
    for (u32 row = 0; row < 2; ++row) {
        for (u32 column = 2; column < 4; ++column) {
            atlas.setU8<3>(row, column, {255, 0, 0});
        }
    }
    root.writeImage("atlas.png", atlas);
    nlohmann::json tiled = manifest("textures/atlas", "3d", "linear");
    tiled["source"] = "atlas.png";
    tiled["tiles"] = {2, 1};
    auto tiles = compileManifest(root, root.writeJson("atlas.texture.json", tiled));
    ASSERT_TRUE(tiles) << tiles.unwrap_err();
    EXPECT_EQ(tiles.unwrap().info.extent, (std::array<u32, 3>{2, 2, 2}));
    const TextureSubresource &base = subresource(tiles.unwrap(), 0, 0);
    EXPECT_EQ(tiles.unwrap().payload[base.offset + 2 * 2 * 4], 255) << "the second tile is slice z = 1";

    std::ofstream(root.path / "grade.cube") << "TITLE \"test\"\n# comment\nLUT_3D_SIZE 2\n"
                                               "0 0 0\n1 0 0\n0 1 0\n1 1 0\n0 0 1\n1 0 1\n0 1 1\n0.25 0.5 0.75\n";
    nlohmann::json lut = manifest("textures/grade", "3d", "data");
    lut["source"] = "grade.cube";
    lut["mips"] = {{"generate", false}};
    auto graded = compileManifest(root, root.writeJson("grade.texture.json", lut));
    ASSERT_TRUE(graded) << graded.unwrap_err();
    EXPECT_EQ(graded.unwrap().info.format, TextureFormat::RGBA32Float);
    EXPECT_EQ(graded.unwrap().info.extent, (std::array<u32, 3>{2, 2, 2}));
    std::array<f32, 4> last{};
    const TextureSubresource &lut_region = subresource(graded.unwrap(), 0, 0);
    std::memcpy(last.data(), graded.unwrap().payload.data() + lut_region.offset + 7 * sizeof(last), sizeof(last));
    EXPECT_EQ(last, (std::array<f32, 4>{0.25F, 0.5F, 0.75F, 1.0F})) << "red varies fastest, blue slowest";

    std::ofstream(root.path / "grade.cube", std::ios::trunc) << "LUT_1D_SIZE 2\n0 0 0\n1 1 1\n";
    EXPECT_FALSE(compileManifest(root, root.path / "grade.texture.json"));
}

TEST(TextureAssetTest, CompilesCubesFromFacesInRhiLayerOrder) {
    TemporaryAssetRoot root;
    nlohmann::json cubes = manifest("cubemaps/pair", "cube_array", "linear");
    cubes["cubes"] = nlohmann::json::array();
    for (int cube = 0; cube < 2; ++cube) {
        nlohmann::json faces;
        for (usize face = 0; face < texture_cube_face_count; ++face) {
            const std::string name = "cube" + std::to_string(cube) + "/" + face_keys[face] + ".png";
            root.writeImage(name, solid(4, {static_cast<u8>(face * 40), static_cast<u8>(cube * 100), 0}));
            faces[face_keys[face]] = name;
        }
        cubes["cubes"].push_back({{"faces", faces}});
    }
    auto array = compileManifest(root, root.writeJson("pair.texture.json", cubes));
    ASSERT_TRUE(array) << array.unwrap_err();
    EXPECT_EQ(array.unwrap().info.dimension, TextureDimension::CubeArray);
    EXPECT_EQ(array.unwrap().info.array_layers, 12U);
    for (u32 layer = 0; layer < 12; ++layer) {
        const auto texel = rgba8(array.unwrap(), 0, layer, 0, 0);
        EXPECT_EQ(texel[0], (layer % 6) * 40) << layer;
        EXPECT_EQ(texel[1], (layer / 6) * 100) << layer;
    }

    nlohmann::json single = manifest("cubemaps/single", "cube", "linear");
    single["faces"] = cubes["cubes"][1]["faces"];
    auto cube = compileManifest(root, root.writeJson("single.texture.json", single));
    ASSERT_TRUE(cube) << cube.unwrap_err();
    EXPECT_EQ(cube.unwrap().info.dimension, TextureDimension::Cube);
    EXPECT_EQ(cube.unwrap().info.array_layers, 6U);
    auto parsed = parseTextureManifest(root.path / "single.texture.json", root.path);
    ASSERT_TRUE(parsed);
    EXPECT_EQ(parsed.unwrap().sampler.address_modes[2], SamplerAddressMode::ClampToEdge)
        << "cube kinds default to clamped addressing";
}

TEST(TextureAssetTest, ProjectsEquirectangularSourcesWithTheCubeFaceConvention) {
    // Longitude quadrants centered on -X (u = 0.25), -Z (0.5), +X (0.75), and +Z (0 / 1); the top and bottom rows
    // are the poles.
    const std::array<u8, 3> positive_x{200, 0, 0};
    const std::array<u8, 3> negative_x{100, 0, 0};
    const std::array<u8, 3> positive_z{50, 0, 0};
    const std::array<u8, 3> negative_z{150, 0, 0};
    const std::array<u8, 3> top{250, 0, 0};
    const std::array<u8, 3> bottom{10, 0, 0};
    Image equirect = Image::createU8(8, 4, 3);
    for (u32 column = 0; column < 8; ++column) {
        const f32 u = (static_cast<f32>(column) + 0.5F) / 8.0F;
        const std::array<u8, 3> color = u < 0.125F   ? positive_z
                                        : u < 0.375F ? negative_x
                                        : u < 0.625F ? negative_z
                                        : u < 0.875F ? positive_x
                                                     : positive_z;
        equirect.setU8<3>(0, column, top);
        equirect.setU8<3>(1, column, color);
        equirect.setU8<3>(2, column, color);
        equirect.setU8<3>(3, column, bottom);
    }
    TemporaryAssetRoot root;
    root.writeImage("sky.png", equirect);
    nlohmann::json json = manifest("cubemaps/sky", "cube", "linear");
    json["source"] = "sky.png";
    json["size"] = 4;
    auto data = compileManifest(root, root.writeJson("sky.texture.json", json));
    ASSERT_TRUE(data) << data.unwrap_err();
    EXPECT_EQ(data.unwrap().info.extent, (std::array<u32, 3>{4, 4, 1}));

    const std::array<std::array<u8, 3>, texture_cube_face_count> expected = {positive_x, negative_x, top,
                                                                             bottom,     positive_z, negative_z};
    for (u32 face = 0; face < texture_cube_face_count; ++face) {
        for (u32 y = 1; y <= 2; ++y) {
            for (u32 x = 1; x <= 2; ++x) {
                EXPECT_EQ(rgba8(data.unwrap(), 0, face, x, y)[0], expected[face][0]) << face_keys[face];
            }
        }
    }
}

TEST(TextureAssetTest, ManifestValidationRejectsInconsistentSettings) {
    TemporaryAssetRoot root;
    root.writeGradient();
    auto rejects = [&](nlohmann::json json, const std::string &needle) {
        auto parsed = parseTextureManifest(root.writeJson("bad.texture.json", json), root.path);
        Result<TextureAssetData, std::string> result =
            parsed ? TextureCompiler{}.compile(parsed.unwrap())
                   : Result<TextureAssetData, std::string>(Err(std::move(parsed).unwrap_err()));
        ASSERT_FALSE(result) << json.dump();
        EXPECT_NE(result.unwrap_err().find(needle), std::string::npos) << result.unwrap_err();
    };
    nlohmann::json good = manifest("textures/bad", "2d", "color");
    good["source"] = "source.png";
    ASSERT_TRUE(compileManifest(root, root.writeJson("good.texture.json", good)));

    nlohmann::json json = good;
    json["schema_version"] = 2;
    rejects(json, "schema_version");
    json = good;
    json["layers"] = {"source.png"};
    rejects(json, "Unknown field 'layers'");
    json = good;
    json["source"] = "../outside.png";
    rejects(json, "escapes the asset root");
    json = good;
    json["usage"] = "linear";
    json["format"] = "rgba8_srgb";
    rejects(json, "requires usage 'color'");
    json = good;
    json["mips"] = {{"levels", 2}};
    rejects(json, "Unknown texture mips field");
    json = good;
    json["sampler"] = {{"wrap", "repeat"}};
    rejects(json, "Unknown texture sampler field");
    json = manifest("textures/bad", "2d_array", "color");
    json["layers"] = {"source.png"};
    json["streaming"] = "virtual";
    rejects(json, "virtual streaming");
    json = manifest("textures/bad", "cube", "color");
    json["source"] = "source.png";
    rejects(json, "requires the face 'size'");
    json = good;
    json["source"] = "source.tga";
    rejects(json, "Unsupported texture source");
    json = good;
    json["source"] = "grade.cube";
    rejects(json, "only a 3d 'source'");
    json = good;
    json["id"] = "textures/./bad";
    rejects(json, "normalized logical path");
}

TEST(TextureAssetTest, SourceExtensionsMatchCaseInsensitively) {
    EXPECT_TRUE(textureImageSource("a/B.PNG"));
    EXPECT_TRUE(textureImageSource("sky.Hdr"));
    EXPECT_TRUE(textureImageSource("sky.exr"));
    EXPECT_TRUE(textureImageSource("sky.EXR"));
    EXPECT_TRUE(textureLutSource("grade.CUBE"));
    EXPECT_FALSE(textureLutSource("grade.png"));

    TemporaryAssetRoot root;
    std::ofstream(root.path / "grade.CUBE") << "LUT_3D_SIZE 2\n"
                                               "0 0 0\n1 0 0\n0 1 0\n1 1 0\n0 0 1\n1 0 1\n0 1 1\n1 1 1\n";
    nlohmann::json lut = manifest("textures/grade", "3d", "data");
    lut["source"] = "grade.CUBE";
    auto graded = compileManifest(root, root.writeJson("grade.texture.json", lut));
    ASSERT_TRUE(graded) << graded.unwrap_err();
    EXPECT_EQ(graded.unwrap().info.extent, (std::array<u32, 3>{2, 2, 2}));
}

TEST(TextureAssetTest, AssetIdsAreNormalizedLogicalPaths) {
    for (const char *id : {"a", "textures/white", "a.b/c_d"}) {
        EXPECT_TRUE(validTextureAssetId(id)) << id;
    }
    for (const char *id : {"", "/a", "a/", "a//b", ".", "a/./b", "../a", "a/..", "a\\b"}) {
        EXPECT_FALSE(validTextureAssetId(id)) << id;
    }
}

TEST(TextureAssetTest, ContentHashCoversTexelsButNotIdSamplerOrStreaming) {
    TemporaryAssetRoot root;
    root.writeGradient();
    auto parsed = parseTextureManifest(root.write2D(), root.path);
    ASSERT_TRUE(parsed);
    TextureAssetDescriptor descriptor = parsed.unwrap();
    const u64 hash = textureContentHash(descriptor);

    TextureAssetDescriptor relabeled = descriptor;
    relabeled.id = "textures/other";
    relabeled.streaming = TextureStreaming::Resident;
    relabeled.sampler.min_filter = SamplerFilter::Nearest;
    EXPECT_EQ(textureContentHash(relabeled), hash);

    TextureAssetDescriptor flipped = descriptor;
    flipped.flip_y = true;
    EXPECT_NE(textureContentHash(flipped), hash);
    TextureAssetDescriptor linear = descriptor;
    linear.content = TextureContent::Linear;
    EXPECT_NE(textureContentHash(linear), hash);

    root.writeGradient("source.png", 10);
    EXPECT_NE(textureContentHash(descriptor), hash);
}

TEST(TextureAssetTest, CookIsIncrementalSharesArtifactsAndPrunesStaleOutputs) {
    TemporaryAssetRoot source;
    TemporaryAssetRoot cooked;
    source.writeGradient();
    source.write2D();
    source.write2D("textures/alias", "alias.texture.json");
    std::filesystem::create_directories(cooked.path / "programs");
    std::ofstream(cooked.path / "programs" / "other.program.json") << "{}";
    const auto authored_files = source.files();

    TextureCompiler::resetDecodeInvocationCount();
    auto first = cookTextureAssets(source.path, cooked.path);
    ASSERT_TRUE(first) << first.unwrap_err();
    EXPECT_EQ(first.unwrap().compiled, 1U);
    EXPECT_EQ(first.unwrap().up_to_date, 1U) << "the alias shares the first texture's artifact";
    EXPECT_EQ(TextureCompiler::decodeInvocationCount(), 1U);
    EXPECT_EQ(source.files(), authored_files);
    EXPECT_EQ(countArtifacts(cooked.path), 1U);

    const auto cooked_manifest = cooked.path / "source.texture.cooked.json";
    const auto manifest_time = std::filesystem::last_write_time(cooked_manifest);
    auto second = cookTextureAssets(source.path, cooked.path);
    ASSERT_TRUE(second) << second.unwrap_err();
    EXPECT_EQ(second.unwrap().compiled, 0U);
    EXPECT_EQ(second.unwrap().removed, 0U);
    EXPECT_EQ(TextureCompiler::decodeInvocationCount(), 1U);
    EXPECT_EQ(std::filesystem::last_write_time(cooked_manifest), manifest_time);

    std::filesystem::remove(source.path / "alias.texture.json");
    source.writeGradient("source.png", 10);
    auto changed = cookTextureAssets(source.path, cooked.path);
    ASSERT_TRUE(changed) << changed.unwrap_err();
    EXPECT_EQ(changed.unwrap().compiled, 1U);
    EXPECT_EQ(changed.unwrap().removed, 2U) << "the alias manifest and the previous artifact";
    EXPECT_EQ(countArtifacts(cooked.path), 1U);
    EXPECT_TRUE(std::filesystem::is_regular_file(cooked.path / "programs" / "other.program.json"));
}

TEST(TextureAssetTest, CookRejectsDuplicateIdsAcrossDimensionsWithoutTouchingOutputs) {
    TemporaryAssetRoot source;
    TemporaryAssetRoot cooked;
    source.writeGradient();
    source.write2D();
    ASSERT_TRUE(cookTextureAssets(source.path, cooked.path));
    const auto previous = cooked.files();

    nlohmann::json array = manifest("textures/source", "2d_array", "color");
    array["layers"] = {"source.png"};
    source.writeJson("array.texture.json", array);
    auto duplicate = cookTextureAssets(source.path, cooked.path);
    ASSERT_FALSE(duplicate);
    EXPECT_NE(duplicate.unwrap_err().find("Duplicate texture id"), std::string::npos) << duplicate.unwrap_err();
    EXPECT_EQ(cooked.files(), previous);
}

TEST(TextureAssetTest, CookedManifestsCarryDimensionSamplerAndAContainedArtifactUri) {
    TemporaryAssetRoot source;
    TemporaryAssetRoot cooked;
    source.writeGradient();
    source.write2D();
    ASSERT_TRUE(cookTextureAssets(source.path, cooked.path));
    const auto manifest_path = cooked.path / "source.texture.cooked.json";
    auto descriptor = parseCookedTextureManifest(manifest_path);
    ASSERT_TRUE(descriptor) << descriptor.unwrap_err();
    EXPECT_EQ(descriptor.unwrap().dimension, TextureDimension::Texture2D);
    EXPECT_EQ(descriptor.unwrap().sampler.address_modes[1], SamplerAddressMode::ClampToEdge);
    EXPECT_TRUE(std::filesystem::is_regular_file(descriptor.unwrap().artifact_path));

    nlohmann::json json;
    std::ifstream(manifest_path) >> json;
    auto rewritten = [&](auto edit) {
        nlohmann::json copy = json;
        edit(copy);
        const auto path = cooked.path / "edited.texture.cooked.json";
        std::ofstream(path, std::ios::trunc) << copy.dump(2);
        auto parsed = parseCookedTextureManifest(path);
        std::filesystem::remove(path);
        return parsed;
    };
    EXPECT_TRUE(rewritten([](nlohmann::json &) {}));
    EXPECT_FALSE(
        rewritten([](nlohmann::json &copy) { copy["artifacts"]["uncompressed"]["uri"] = "../escape.cooked.vtex"; }));
    EXPECT_FALSE(rewritten([](nlohmann::json &copy) { copy["artifacts"]["uncompressed"]["content_hash"] = "xyz"; }));
    EXPECT_FALSE(rewritten([](nlohmann::json &copy) { copy["artifacts"].erase("uncompressed"); }));
    EXPECT_FALSE(rewritten([](nlohmann::json &copy) { copy["dimension"] = "4d"; }));
    EXPECT_FALSE(rewritten([](nlohmann::json &copy) { copy["schema_version"] = 1; }));
}

TEST(TextureAssetTest, RegistryReadsOnlyCookedManifestsAndKeysResourcesBySampler) {
    TemporaryAssetRoot source;
    TemporaryAssetRoot cooked;
    source.writeGradient();
    source.write2D();
    nlohmann::json nearest = manifest("textures/nearest", "2d", "color");
    nearest["source"] = "source.png";
    nearest["sampler"] = {{"min_filter", "nearest"}};
    source.writeJson("nearest.texture.json", nearest);
    ASSERT_TRUE(cookTextureAssets(source.path, cooked.path));

    CookedTextureRegistry authored(source.path);
    ASSERT_TRUE(authored.scan());
    EXPECT_TRUE(authored.descriptors().empty()) << "authored manifests are cook inputs, never runtime assets";

    CookedTextureRegistry registry(cooked.path);
    auto scanned = registry.scan();
    ASSERT_TRUE(scanned) << scanned.unwrap_err();
    ASSERT_EQ(registry.descriptors().size(), 2U);
    EXPECT_TRUE(registry.validate());
    const CookedTextureDescriptor *linear = registry.find("textures/source");
    const CookedTextureDescriptor *point = registry.find("textures/nearest");
    ASSERT_NE(linear, nullptr);
    ASSERT_NE(point, nullptr);
    EXPECT_EQ(linear->content_hash, point->content_hash);
    EXPECT_EQ(linear->artifact_path, point->artifact_path);
    EXPECT_NE(linear->resourceHash(), point->resourceHash());

    TextureCompiler::resetDecodeInvocationCount();
    auto loaded = readTextureArtifact(linear->artifact_path, linear->content_hash);
    ASSERT_TRUE(loaded) << loaded.unwrap_err();
    EXPECT_EQ(TextureCompiler::decodeInvocationCount(), 0U);
}

TEST(TextureAssetTest, RejectsCorruptArtifacts) {
    TemporaryAssetRoot root;
    root.writeGradient();
    auto compiled = compileManifest(root, root.write2D());
    ASSERT_TRUE(compiled);
    const auto artifact = root.path / "corrupt.cooked.vtex";
    ASSERT_TRUE(writeTextureArtifact(compiled.unwrap(), artifact));
    auto bytes = [&]() {
        std::ifstream input(artifact, std::ios::binary);
        return std::vector<char>((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    }();
    auto rewrite = [&](const std::vector<char> &contents) {
        std::ofstream(artifact, std::ios::binary | std::ios::trunc)
            .write(contents.data(), static_cast<std::streamsize>(contents.size()));
    };

    auto bad_magic = bytes;
    bad_magic[0] = 'X';
    rewrite(bad_magic);
    EXPECT_FALSE(readTextureArtifact(artifact));
    EXPECT_FALSE(readTextureArtifactHash(artifact));

    auto truncated = bytes;
    truncated.resize(truncated.size() - 1);
    rewrite(truncated);
    EXPECT_FALSE(readTextureArtifact(artifact));

    rewrite(bytes);
    EXPECT_TRUE(readTextureArtifact(artifact));
}

TEST(TextureAssetTest, TypedDescriptorsInvertStorageCreateInfo) {
    TextureCreateInfo info;
    info.dimension = TextureDimension::CubeArray;
    info.extent = {8, 8, 1};
    info.array_layers = 12;
    info.mip_levels = 4;
    auto cubes = typedTextureDescriptor<TextureCubeArrayDescriptor>(info);
    ASSERT_TRUE(cubes);
    EXPECT_EQ(cubes->cubes, 2U);
    EXPECT_EQ(cubes->size, 8U);
    EXPECT_FALSE(typedTextureDescriptor<TextureCubeMapDescriptor>(info)) << "dimension must match";
    info.array_layers = 7;
    EXPECT_FALSE(typedTextureDescriptor<TextureCubeArrayDescriptor>(info));

    info = {};
    info.dimension = TextureDimension::Texture2DArray;
    info.extent = {4, 2, 1};
    info.array_layers = 3;
    auto layers = typedTextureDescriptor<Texture2DArrayDescriptor>(info);
    ASSERT_TRUE(layers);
    EXPECT_EQ(layers->layers, 3U);
    EXPECT_EQ(layers->size, (std::array<u32, 2>{4, 2}));
}

TEST(TextureAssetTest, BuiltinManifestsCompile) {
    const std::filesystem::path asset_root = std::filesystem::path(vernon_base_dir) / "assets" / "builtin";
    const std::array<std::pair<const char *, TextureDimension>, 3> manifests = {{
        {"textures/white/white.texture.json", TextureDimension::Texture2D},
        {"textures/landscape/layers.texture.json", TextureDimension::Texture2DArray},
        {"cubemaps/Skybox/skybox.texture.json", TextureDimension::Cube},
    }};
    for (const auto &[relative, dimension] : manifests) {
        auto descriptor = parseTextureManifest(asset_root / relative, asset_root);
        ASSERT_TRUE(descriptor) << descriptor.unwrap_err();
        EXPECT_EQ(descriptor.unwrap().dimension, dimension) << relative;
        auto data = TextureCompiler{}.compile(descriptor.unwrap());
        ASSERT_TRUE(data) << data.unwrap_err();
        EXPECT_TRUE(data.unwrap().validate()) << relative;
    }
}

TEST(TextureAssetTest, HalfFloatRoundTripAndHdrExrCompilation) {
    for (const f32 sample : {0.0F, -0.0F, 1.0F, -1.0F, 0.5F, 2.5F, 65504.0F, 0.00006103515625F}) {
        const f32 round_tripped = halfToFloat(floatToHalf(sample));
        EXPECT_NEAR(round_tripped, sample, std::abs(sample) * 1.0e-3F + 1.0e-6F) << sample;
    }

    TemporaryAssetRoot root;
    const Image hdr_image = Image::createF32(2, 2, std::array<f32, 3>{4.0F, 2.0F, 0.5F});
    ASSERT_TRUE(writeHdr(root.path / "sky.hdr", hdr_image));
    ASSERT_TRUE(writeExr(root.path / "sky.exr", hdr_image));

    for (const char *file : {"sky.hdr", "sky.exr"}) {
        nlohmann::json json = manifest(std::string("textures/") + file, "2d", "hdr");
        json["source"] = file;
        json["mips"] = {{"generate", false}};
        auto compiled = compileManifest(root, root.writeJson(std::string(file) + ".texture.json", json));
        ASSERT_TRUE(compiled) << file << ": " << compiled.unwrap_err();
        EXPECT_EQ(compiled.unwrap().info.format, TextureFormat::RGBA16Float) << file;
        const TextureSubresource &base = subresource(compiled.unwrap(), 0, 0);
        std::array<u16, 4> texel{};
        std::memcpy(texel.data(), compiled.unwrap().payload.data() + base.offset, sizeof(texel));
        EXPECT_NEAR(halfToFloat(texel[0]), 4.0F, 0.05F) << file;
        EXPECT_NEAR(halfToFloat(texel[1]), 2.0F, 0.05F) << file;
        EXPECT_NEAR(halfToFloat(texel[2]), 0.5F, 0.05F) << file;
        EXPECT_NEAR(halfToFloat(texel[3]), 1.0F, 0.01F) << file;
    }
}

} // namespace
} // namespace vernon::render

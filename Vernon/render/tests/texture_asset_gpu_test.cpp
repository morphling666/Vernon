#include "asset/asset_service.h"
#include "render/image.h"
#include "render/texture/asset/texture_asset_provider.h"
#include "testing/common.h"

#include <nlohmann/json.hpp>

#include <chrono>
#include <fstream>

namespace vernon::asset {
namespace {

class TextureAssetGpuTest : public vernon::AppTestEnvironment {
public:
    TextureAssetGpuTest() {
        constexpr u8 blue = 20;
        constexpr u8 green = 40;
        constexpr u8 red = 200;
        constexpr u8 alpha = 255;
        const auto suffix = std::chrono::steady_clock::now().time_since_epoch().count();
        root_ = std::filesystem::temp_directory_path() / ("vernon_texture_gpu_" + std::to_string(suffix));
        std::filesystem::create_directories(sourceRoot());

        const render::Image image = render::Image::createU8(4, 4, std::array<u8, 4>{red, green, blue, alpha});
        EXPECT_TRUE(render::writePng(sourceRoot() / "color.png", image));
        writeManifest("color.texture.json", {{"id", "textures/gpu_test"}, {"source", "color.png"}});
        writeManifest("layers.texture.json", {{"id", "textures/gpu_layers"},
                                              {"dimension", "2d_array"},
                                              {"layers", {"color.png", "color.png", "color.png"}}});
    }

    TextureAssetGpuTest(const TextureAssetGpuTest &) = delete;
    TextureAssetGpuTest &operator=(const TextureAssetGpuTest &) = delete;
    TextureAssetGpuTest(TextureAssetGpuTest &&) = delete;
    TextureAssetGpuTest &operator=(TextureAssetGpuTest &&) = delete;
    ~TextureAssetGpuTest() override { std::filesystem::remove_all(root_); }

protected:
    std::filesystem::path sourceRoot() const { return root_ / "source"; }
    std::filesystem::path cookedRoot() const { return root_ / "cooked"; }

    void writeManifest(const std::string &name, const nlohmann::json &fields) const {
        nlohmann::json manifest = {{"schema_version", render::texture_manifest_version}, {"type", "texture"}};
        manifest.update(fields);
        std::ofstream(sourceRoot() / name, std::ios::trunc) << manifest.dump(2);
    }

    Result<Unit, std::string> cookAndMount() const {
        auto cooked = render::cookTextureAssets(sourceRoot(), cookedRoot());
        if (!cooked) {
            return Err(std::move(cooked).unwrap_err());
        }
        return AssetService::mount(cookedRoot());
    }

private:
    std::filesystem::path root_;
};

TEST_F(TextureAssetGpuTest, UploadsCookedMipsAndSharesTheGpuTexture) {
    auto mounted = cookAndMount();
    ASSERT_TRUE(mounted) << mounted.unwrap_err();
    render::TextureCompiler::resetDecodeInvocationCount();
    auto first = AssetService::load<render::Texture2D>("textures/gpu_test");
    ASSERT_TRUE(first) << first.unwrap_err();
    auto second = AssetService::load<render::Texture2D>("textures/gpu_test");
    ASSERT_TRUE(second) << second.unwrap_err();
    EXPECT_EQ(render::TextureCompiler::decodeInvocationCount(), 0U);
    EXPECT_EQ(first.unwrap().shared(), second.unwrap().shared());
    EXPECT_TRUE(first.unwrap()->valid());
    EXPECT_EQ(first.unwrap()->descriptor().size[0], 4U);
    EXPECT_EQ(first.unwrap()->descriptor().mip_levels, 3U);
    EXPECT_TRUE(AssetService::validate());

    render::Texture2D external = *first.unwrap();
    ASSERT_TRUE(AssetService::clear());
    EXPECT_TRUE(external.valid());
}

TEST_F(TextureAssetGpuTest, LoadsArraysThroughTheirOwnProviderOnly) {
    auto mounted = cookAndMount();
    ASSERT_TRUE(mounted) << mounted.unwrap_err();
    auto layers = AssetService::load<render::Texture2DArray>("textures/gpu_layers");
    ASSERT_TRUE(layers) << layers.unwrap_err();
    EXPECT_EQ(layers.unwrap()->descriptor().layers, 3U);
    EXPECT_TRUE(AssetService::validate());

    auto as_2d = AssetService::load<render::Texture2D>("textures/gpu_layers");
    ASSERT_FALSE(as_2d);
    EXPECT_NE(as_2d.unwrap_err().find("is 2d_array, not 2d"), std::string::npos) << as_2d.unwrap_err();
}

TEST_F(TextureAssetGpuTest, AuthoredRootsDoNotProvideTextures) {
    auto mounted = AssetService::mount(sourceRoot());
    ASSERT_TRUE(mounted) << mounted.unwrap_err();
    auto texture = AssetService::load<render::Texture2D>("textures/gpu_test");
    ASSERT_FALSE(texture);
    EXPECT_NE(texture.unwrap_err().find("Unknown texture asset id"), std::string::npos) << texture.unwrap_err();
}

TEST_F(TextureAssetGpuTest, ExplicitVirtualStreamingDoesNotFallbackToResident) {
    writeManifest("color.texture.json",
                  {{"id", "textures/gpu_test"}, {"source", "color.png"}, {"streaming", "virtual"}});
    auto mounted = cookAndMount();
    ASSERT_TRUE(mounted) << mounted.unwrap_err();
    auto texture = AssetService::load<render::Texture2D>("textures/gpu_test");
    ASSERT_FALSE(texture);
    EXPECT_NE(texture.unwrap_err().find("Unsupported:"), std::string::npos) << texture.unwrap_err();
}

TEST_F(TextureAssetGpuTest, TransientImportsDecodeOncePerContentAndSampler) {
    auto provider = AssetService::provider<render::Texture2DProvider>();
    ASSERT_TRUE(provider) << provider.unwrap_err();
    render::TextureCompiler::resetDecodeInvocationCount();
    auto first = provider.unwrap().get().import(sourceRoot() / "color.png");
    auto second = provider.unwrap().get().import(sourceRoot() / "color.png");
    ASSERT_TRUE(first) << first.unwrap_err();
    ASSERT_TRUE(second) << second.unwrap_err();
    EXPECT_EQ(first.unwrap().shared(), second.unwrap().shared());
    EXPECT_EQ(render::TextureCompiler::decodeInvocationCount(), 1U);

    render::SamplerDescriptor2D nearest;
    nearest.min_filter = render::SamplerFilter::Nearest;
    auto resampled = provider.unwrap().get().import(sourceRoot() / "color.png", nearest);
    ASSERT_TRUE(resampled) << resampled.unwrap_err();
    EXPECT_NE(resampled.unwrap().shared(), first.unwrap().shared());
    EXPECT_EQ(resampled.unwrap()->defaultSampler(), nearest);
}

TEST_F(TextureAssetGpuTest, TransientImportsLoadByTheirIdUntilCleared) {
    auto provider = AssetService::provider<render::Texture2DProvider>();
    ASSERT_TRUE(provider) << provider.unwrap_err();
    auto imported = provider.unwrap().get().import(sourceRoot() / "color.png");
    ASSERT_TRUE(imported) << imported.unwrap_err();
    render::SamplerDescriptor2D nearest;
    nearest.min_filter = render::SamplerFilter::Nearest;
    auto resampled = provider.unwrap().get().import(sourceRoot() / "color.png", nearest);
    ASSERT_TRUE(resampled) << resampled.unwrap_err();
    EXPECT_NE(imported.unwrap().id().string(), resampled.unwrap().id().string());
    for (const AssetHandle<render::Texture2D> *handle : {&imported.unwrap(), &resampled.unwrap()}) {
        auto loaded = AssetService::load<render::Texture2D>(handle->id());
        ASSERT_TRUE(loaded) << loaded.unwrap_err();
        EXPECT_EQ(loaded.unwrap().shared(), handle->shared());
    }
    EXPECT_TRUE(AssetService::validate());

    ASSERT_TRUE(AssetService::clear<render::Texture2D>());
    auto cleared = AssetService::load<render::Texture2D>(imported.unwrap().id());
    ASSERT_FALSE(cleared);
    EXPECT_NE(cleared.unwrap_err().find("Unknown texture asset id"), std::string::npos) << cleared.unwrap_err();
}

TEST_F(TextureAssetGpuTest, CookedTexturesCannotTakeTransientIds) {
    writeManifest("color.texture.json",
                  {{"id", std::string(render::transient_texture_prefix) + "color"}, {"source", "color.png"}});
    auto mounted = cookAndMount();
    ASSERT_FALSE(mounted);
    EXPECT_NE(mounted.unwrap_err().find("uses the transient import prefix"), std::string::npos) << mounted.unwrap_err();
}

} // namespace
} // namespace vernon::asset

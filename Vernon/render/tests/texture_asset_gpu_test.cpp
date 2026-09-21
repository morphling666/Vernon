#include "asset/asset_service.h"
#include "render/asset/texture/texture_asset.h"
#include "tests/common.h"

#include <nlohmann/json.hpp>

#include <chrono>
#include <fstream>

namespace vernon::asset {
namespace {

class TextureAssetGpuTest : public vernon::AppTestEnvironment {
public:
    TextureAssetGpuTest() {
        constexpr int blue = 20;
        constexpr int green = 40;
        constexpr int red = 200;
        constexpr int alpha = 255;
        const auto suffix = std::chrono::steady_clock::now().time_since_epoch().count();
        root_ = std::filesystem::temp_directory_path() / ("vernon_texture_gpu_" + std::to_string(suffix));
        std::filesystem::create_directories(root_);

        cv::Mat image(4, 4, CV_8UC4, cv::Scalar(blue, green, red, alpha));
        cv::imwrite((root_ / "color.png").string(), image);
        nlohmann::json manifest = {
            {"schema_version", render::texture_manifest_version},
            {"type", "texture"},
            {"id", "textures/gpu_test"},
            {"source", "color.png"},
        };
        std::ofstream output(root_ / "color.texture.json");
        output << manifest.dump(2);
    }

    TextureAssetGpuTest(const TextureAssetGpuTest &) = delete;
    TextureAssetGpuTest &operator=(const TextureAssetGpuTest &) = delete;
    TextureAssetGpuTest(TextureAssetGpuTest &&) = delete;
    TextureAssetGpuTest &operator=(TextureAssetGpuTest &&) = delete;
    ~TextureAssetGpuTest() override { std::filesystem::remove_all(root_); }

protected:
    const std::filesystem::path &assetRoot() const { return root_; }

private:
    std::filesystem::path root_;
};

TEST_F(TextureAssetGpuTest, UploadsCookedMipsAndDeduplicatesGpuTexture) {
    auto mounted = AssetService::mount(assetRoot());
    ASSERT_TRUE(mounted) << mounted.unwrap_err();
    auto first = AssetService::load<render::Texture2D>("textures/gpu_test");
    ASSERT_TRUE(first) << first.unwrap_err();
    auto second = AssetService::load<render::Texture2D>("textures/gpu_test", AssetLoadOptions{false});
    ASSERT_TRUE(second) << second.unwrap_err();
    EXPECT_EQ(first.unwrap().shared(), second.unwrap().shared());
    EXPECT_EQ(first.unwrap()->textureId(), second.unwrap()->textureId());
    EXPECT_TRUE(first.unwrap()->valid());
    EXPECT_EQ(first.unwrap()->descriptor().size[0], 4);
    EXPECT_EQ(first.unwrap()->descriptor().size[1], 4);
    EXPECT_TRUE(AssetService::validate());

    render::Texture2D external = *first.unwrap();
    ASSERT_TRUE(AssetService::clear());
    EXPECT_TRUE(external.valid());
}

TEST_F(TextureAssetGpuTest, ExplicitVirtualStreamingDoesNotFallbackToResident) {
    const auto manifest_path = assetRoot() / "color.texture.json";
    std::ifstream input(manifest_path);
    nlohmann::json manifest;
    input >> manifest;
    input.close();
    manifest["streaming"] = "virtual";
    std::ofstream output(manifest_path, std::ios::trunc);
    output << manifest.dump(2);
    output.close();

    auto mounted = AssetService::mount(assetRoot());
    ASSERT_TRUE(mounted) << mounted.unwrap_err();
    auto texture = AssetService::load<render::Texture2D>("textures/gpu_test");
    ASSERT_FALSE(texture);
    EXPECT_NE(texture.unwrap_err().find("Unsupported:"), std::string::npos);
}

} // namespace
} // namespace vernon::asset

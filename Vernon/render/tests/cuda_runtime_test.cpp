#if defined(VERNON_HAS_CUDA_RUNTIME) && defined(VERNON_HAS_COOKED_PIPELINE_TEST_ASSETS)
#include "asset/asset_service.h"

#include <gtest/gtest.h>

#include "render/asset/shader/pipeline_asset.h"

#include <array>
#include <string>

namespace vernon::render {
namespace {

std::string toString(VernonStringView value) {
    return value.data ? std::string(value.data, value.size) : std::string{};
}

struct AssetServiceGuard {
    ~AssetServiceGuard() { asset::AssetService::destroy(); }
};

TEST(CudaRuntimeTest, InvokesCudaPipelineWithPersistentTensor) {
    const VernonRuntimeCapabilities capabilities = vernonRuntimeGetCapabilities(VERNON_RUNTIME_CUDA);
    if (!capabilities.available) {
        GTEST_SKIP() << toString(capabilities.diagnostic);
    }
    ASSERT_TRUE(capabilities.supports_compute);
    ASSERT_TRUE(capabilities.supports_storage_buffers);

    asset::AssetServiceConfig config;
    config.addProvider<PipelineProvider>();
    ASSERT_TRUE(asset::AssetService::init(std::move(config)));
    AssetServiceGuard asset_service_guard;

    const std::filesystem::path root = std::filesystem::path(VERNON_COOKED_PIPELINE_TEST_ASSET_ROOT) / "cuda_scale";

    auto provider = asset::AssetService::provider<PipelineProvider>();
    ASSERT_TRUE(provider) << provider.unwrap_err();
    auto mounted = provider.unwrap().get().mount(root);
    ASSERT_TRUE(mounted) << mounted.unwrap_err();
    auto asset = asset::AssetService::load<PipelineAsset>("pipelines/scale");
    ASSERT_TRUE(asset) << asset.unwrap_err();
    auto pipeline = asset.unwrap()->resolve({});
    ASSERT_TRUE(pipeline) << pipeline.unwrap_err();

    constexpr std::array<float, 4> input = {1.0F, 2.0F, 3.0F, 4.0F};
    auto tensor_result = pipeline.unwrap()->createTensor("values", {4}, input.data(), sizeof(input));
    ASSERT_TRUE(tensor_result) << tensor_result.unwrap_err();
    PipelineTensor tensor = std::move(tensor_result).unwrap();
    EXPECT_FALSE(pipeline.unwrap()->createTensor("values", {3}));

    PipelineInvocation first(*pipeline.unwrap());
    ASSERT_TRUE(first.bind("values", tensor));
    ASSERT_TRUE(first.bind("factor", 2.0F));
    EXPECT_FALSE(first.bind("unknown", tensor));
    ASSERT_TRUE(first.invoke());
    ASSERT_TRUE(pipeline.unwrap()->synchronize());

    std::array<float, 4> output{};
    ASSERT_TRUE(tensor.download(output.data(), sizeof(output)));
    EXPECT_EQ(output, (std::array<float, 4>{2.0F, 4.0F, 6.0F, 8.0F}));

    constexpr std::array<float, 4> second_input = {5.0F, 6.0F, 7.0F, 8.0F};
    ASSERT_TRUE(tensor.upload(second_input.data(), sizeof(second_input)));
    PipelineInvocation second(*pipeline.unwrap());
    ASSERT_TRUE(second.bind("values", tensor));
    ASSERT_TRUE(second.bind("factor", 3.0F));
    ASSERT_TRUE(second.invoke());
    ASSERT_TRUE(pipeline.unwrap()->synchronize());
    ASSERT_TRUE(tensor.download(output.data(), sizeof(output)));
    EXPECT_EQ(output, (std::array<float, 4>{15.0F, 18.0F, 21.0F, 24.0F}));
}

} // namespace
} // namespace vernon::render
#endif

#if defined(VERNON_HAS_COOKED_PIPELINE_TEST_ASSETS) && defined(VERNON_HAS_CPU_PIPELINE_TEST_ASSET)
#include "asset/asset_service.h"

#include <gtest/gtest.h>

#include "render/asset/shader/pipeline_asset.h"

#include <array>

namespace vernon::render {
namespace {

struct CpuAssetServiceGuard {
    ~CpuAssetServiceGuard() { asset::AssetService::destroy(); }
};

TEST(CpuRuntimeTest, InvokesCookedPipelineAssetWithPersistentTensor) {
    const VernonRuntimeCapabilities capabilities = vernonRuntimeGetCapabilities(VERNON_RUNTIME_CPU);
    ASSERT_TRUE(capabilities.available);
    ASSERT_TRUE(capabilities.supports_compute);

    asset::AssetServiceConfig config;
    config.addProvider<PipelineProvider>();
    ASSERT_TRUE(asset::AssetService::init(std::move(config)));
    CpuAssetServiceGuard asset_service_guard;

    auto provider = asset::AssetService::provider<PipelineProvider>();
    ASSERT_TRUE(provider) << provider.unwrap_err();
    const std::filesystem::path root = std::filesystem::path(VERNON_COOKED_PIPELINE_TEST_ASSET_ROOT) / "cpu_scale";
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

    PipelineInvocation invocation(*pipeline.unwrap());
    ASSERT_TRUE(invocation.bind("values", tensor));
    ASSERT_TRUE(invocation.bind("factor", 3.0F));
    invocation.setComputeGrid(4, 1, 1);
    ASSERT_TRUE(invocation.invoke());

    std::array<float, 4> output{};
    ASSERT_TRUE(tensor.download(output.data(), sizeof(output)));
    EXPECT_EQ(output, (std::array<float, 4>{3.0F, 6.0F, 9.0F, 12.0F}));
}

} // namespace
} // namespace vernon::render
#endif

#include "asset/asset_service.h"
#include "program/program_binding.h"
#include "program/program_provider.h"

#include <gtest/gtest.h>

#include <array>
#include <filesystem>
#include <string>

namespace vernon::program {
namespace {

struct AssetServiceGuard {
    ~AssetServiceGuard() { asset::AssetService::destroy(); }
};

std::string toString(VernonStringView value) {
    return value.data != nullptr ? std::string(value.data, value.size) : std::string{};
}

void invokeScaleProgram(const std::filesystem::path &root, VernonRuntimeBackend backend) {
    const VernonRuntimeCapabilities capabilities = vernonRuntimeGetCapabilities(backend);
    ASSERT_TRUE(capabilities.available) << toString(capabilities.diagnostic);
    ASSERT_TRUE(capabilities.supports_compute);

    asset::AssetServiceConfig config;
    config.addProvider<ProgramProvider>();
    ASSERT_TRUE(asset::AssetService::init(std::move(config)));
    AssetServiceGuard guard;

    auto provider = asset::AssetService::provider<ProgramProvider>();
    ASSERT_TRUE(provider) << provider.unwrap_err();
    ASSERT_TRUE(provider.unwrap().get().mount(root));
    auto asset = asset::AssetService::load<ProgramAsset>("pipelines/scale");
    ASSERT_TRUE(asset) << asset.unwrap_err();
    auto executable = asset.unwrap()->resolve();
    ASSERT_TRUE(executable) << executable.unwrap_err();

    std::array<float, 4> values{1.0F, 2.0F, 3.0F, 4.0F};
    const ProgramTensorView tensor = ProgramTensorView::host(values.data(), VERNON_DATA_F32, VERNON_ACCESS_READ_WRITE,
                                                             {4}, {sizeof(float)}, sizeof(values));
    ProgramBindingSet bindings(executable.unwrap());
    ASSERT_TRUE(bindings.bind("values", tensor));
    ASSERT_TRUE(bindings.bind("factor", 3.0F));
    ASSERT_FALSE(bindings.bind("unknown", tensor));

    ProgramInvocation first(bindings);
    first.setComputeGrid(4);
    auto invoked = first.invoke();
    ASSERT_TRUE(invoked) << invoked.unwrap_err();
    EXPECT_EQ(values, (std::array<float, 4>{3.0F, 6.0F, 9.0F, 12.0F}));

    ASSERT_TRUE(bindings.update("factor", 2.0F));
    ProgramInvocation second(bindings);
    second.setComputeGrid(4);
    invoked = second.invoke();
    ASSERT_TRUE(invoked) << invoked.unwrap_err();
    EXPECT_EQ(values, (std::array<float, 4>{6.0F, 12.0F, 18.0F, 24.0F}));
}

#if defined(VERNON_HAS_CPU_PROGRAM_TEST_ASSET)
TEST(ProgramRuntimeTest, InvokesCpuProgramWithPersistentBindings) {
    invokeScaleProgram(std::filesystem::path(VERNON_PROGRAM_TEST_ASSET_ROOT) / "cpu_scale", VERNON_RUNTIME_CPU);
}
#endif

#if defined(VERNON_HAS_CUDA_RUNTIME)
TEST(ProgramRuntimeTest, InvokesCudaProgramWithPersistentBindings) {
    const VernonRuntimeCapabilities capabilities = vernonRuntimeGetCapabilities(VERNON_RUNTIME_CUDA);
    if (!capabilities.available) {
        GTEST_SKIP() << toString(capabilities.diagnostic);
    }
    invokeScaleProgram(std::filesystem::path(VERNON_PROGRAM_TEST_ASSET_ROOT) / "cuda_scale", VERNON_RUNTIME_CUDA);
}
#endif

#if defined(VERNON_HAS_CPU_PROGRAM_TEST_ASSET)
TEST(ProgramProviderTest, RejectsDuplicateProgramIds) {
    ProgramProvider provider;
    ASSERT_TRUE(provider.initialize());
    const auto root = std::filesystem::path(VERNON_PROGRAM_TEST_ASSET_ROOT) / "cpu_scale";
    ASSERT_TRUE(provider.mount(root));
    auto duplicate = provider.mount(root);
    ASSERT_FALSE(duplicate);
    EXPECT_NE(duplicate.unwrap_err().find("Duplicate Program asset id"), std::string::npos);
    provider.shutdown();
}
#endif

TEST(ProgramProviderTest, IgnoresRetiredPipelineManifests) {
    ProgramProvider provider;
    ASSERT_TRUE(provider.initialize());
    const auto root = std::filesystem::path(VERNON_PROGRAM_TEST_ASSET_ROOT) / "legacy_ignored";
    ASSERT_TRUE(provider.mount(root));
    EXPECT_FALSE(provider.load(asset::AssetId("pipelines/legacy"), {}));
    provider.shutdown();
}

} // namespace
} // namespace vernon::program

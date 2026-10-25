#include "asset/asset_service.h"
#include "program/core/program_binding.h"
#include "program/core/program_graph.h"
#include "program/core/program_invocation.h"
#include "program/core/program_provider.h"

#include <gtest/gtest.h>

#include <array>
#include <filesystem>
#include <fstream>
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
    auto asset = asset::AssetService::load<ProgramAsset>("tests/scale");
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
    EXPECT_FALSE(hasProgramAutodiff(*executable.unwrap()));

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

TEST(ProgramRuntimeTest, ResolvesTypeVariantsAndBindsStructValues) {
    asset::AssetServiceConfig config;
    config.addProvider<ProgramProvider>();
    ASSERT_TRUE(asset::AssetService::init(std::move(config)));
    AssetServiceGuard guard;

    auto provider = asset::AssetService::provider<ProgramProvider>();
    ASSERT_TRUE(provider) << provider.unwrap_err();
    ASSERT_TRUE(provider.unwrap().get().mount(std::filesystem::path(VERNON_PROGRAM_TEST_ASSET_ROOT) / "cpu_operators"));
    auto asset = asset::AssetService::load<ProgramAsset>("tests/operators");
    ASSERT_TRUE(asset) << asset.unwrap_err();

    const std::string module = "Vernon.program.tests.programs.test_programs:";
    ProgramVariant scaled_variant;
    ASSERT_TRUE(scaled_variant.set("OPERATOR", ProgramTypeValue{module + "Scaled"}));
    auto scaled = asset.unwrap()->resolve(scaled_variant);
    ASSERT_TRUE(scaled) << scaled.unwrap_err();
    const ProgramParameter *affine = scaled.unwrap()->findParameter("operator.affine");
    ASSERT_NE(affine, nullptr);
    ASSERT_TRUE(affine->value_layout.structured());
    ASSERT_EQ(affine->value_layout.byte_size, 2 * sizeof(float));
    ASSERT_EQ(affine->value_layout.leaves.size(), 2);
    EXPECT_EQ(affine->value_layout.leaves[0].path.front().field, "scale");
    EXPECT_EQ(affine->value_layout.leaves[1].path.front().field, "offset");
    EXPECT_EQ(affine->value_layout.leaves[1].byte_offset, sizeof(float));

    std::array<float, 3> values{1.0F, 2.0F, 3.0F};
    ProgramBindingSet bindings(scaled.unwrap());
    ASSERT_TRUE(
        bindings.bind("values", ProgramTensorView::host(values.data(), VERNON_DATA_F32, VERNON_ACCESS_READ_WRITE, {3},
                                                        {sizeof(float)}, sizeof(values))));
    EXPECT_FALSE(bindings.bind("operator.affine", 2.0F));
    const std::array<float, 2> double_plus_one{2.0F, 1.0F};
    EXPECT_FALSE(bindings.bindValue("operator.affine", double_plus_one.data(), sizeof(float)));
    ASSERT_TRUE(bindings.bindValue("operator.affine", double_plus_one.data(), sizeof(double_plus_one)));
    ProgramInvocation first(bindings);
    first.setComputeGrid(3);
    ASSERT_TRUE(first.invoke());
    EXPECT_EQ(values, (std::array<float, 3>{3.0F, 5.0F, 7.0F}));

    const std::array<float, 2> halve{0.5F, 0.0F};
    ASSERT_TRUE(bindings.updateValue("operator.affine", halve.data(), sizeof(halve)));
    EXPECT_FALSE(bindings.update("operator.affine", 1.0F));
    const u64 reused_before_change = bindings.telemetry().unwrap().reuse_count;
    ProgramInvocation second(bindings);
    second.setComputeGrid(3);
    ASSERT_TRUE(second.invoke());
    EXPECT_EQ(values, (std::array<float, 3>{1.5F, 2.5F, 3.5F}));
    const u64 reused_after_change = bindings.telemetry().unwrap().reuse_count;

    ASSERT_TRUE(bindings.updateValue("operator.affine", halve.data(), sizeof(halve)));
    ProgramInvocation unchanged(bindings);
    unchanged.setComputeGrid(3);
    ASSERT_TRUE(unchanged.invoke());
    EXPECT_EQ(values, (std::array<float, 3>{0.75F, 1.25F, 1.75F}));
    EXPECT_GT(bindings.telemetry().unwrap().reuse_count - reused_after_change,
              reused_after_change - reused_before_change);
    values = {1.5F, 2.5F, 3.5F};

    ProgramVariant clamped_variant;
    ASSERT_TRUE(clamped_variant.set("OPERATOR", ProgramTypeValue{module + "Clamped"}));
    auto clamped = asset.unwrap()->resolve(clamped_variant);
    ASSERT_TRUE(clamped) << clamped.unwrap_err();
    EXPECT_EQ(clamped.unwrap()->findParameter("operator.affine"), nullptr);
    ProgramBindingSet clamped_bindings(clamped.unwrap());
    ASSERT_TRUE(clamped_bindings.bind("values",
                                      ProgramTensorView::host(values.data(), VERNON_DATA_F32, VERNON_ACCESS_READ_WRITE,
                                                              {3}, {sizeof(float)}, sizeof(values))));
    ASSERT_TRUE(clamped_bindings.bind("operator.limit", 2.0F));
    ProgramInvocation third(clamped_bindings);
    third.setComputeGrid(3);
    ASSERT_TRUE(third.invoke());
    EXPECT_EQ(values, (std::array<float, 3>{1.5F, 2.0F, 2.0F}));

    ProgramVariant unknown_variant;
    ASSERT_TRUE(unknown_variant.set("OPERATOR", ProgramTypeValue{module + "Missing"}));
    EXPECT_FALSE(asset.unwrap()->resolve(unknown_variant));
    EXPECT_FALSE(unknown_variant.set("EMPTY", ProgramTypeValue{}));
}

TEST(ProgramRuntimeTest, RunsCpuProgramPullback) {
    asset::AssetServiceConfig config;
    config.addProvider<ProgramProvider>();
    ASSERT_TRUE(asset::AssetService::init(std::move(config)));
    AssetServiceGuard guard;

    auto provider = asset::AssetService::provider<ProgramProvider>();
    ASSERT_TRUE(provider) << provider.unwrap_err();
    const auto root = std::filesystem::path(VERNON_PROGRAM_TEST_ASSET_ROOT) / "cpu_square";
    ASSERT_TRUE(provider.unwrap().get().mount(root));
    auto asset = asset::AssetService::load<ProgramAsset>("tests/square");
    ASSERT_TRUE(asset) << asset.unwrap_err();
    auto executable = asset.unwrap()->resolve();
    ASSERT_TRUE(executable) << executable.unwrap_err();
    ASSERT_TRUE(hasProgramAutodiff(*executable.unwrap()));

    float source = 3.0F;
    float output = 0.0F;
    ProgramBindingSet bindings(executable.unwrap());
    ASSERT_TRUE(bindings.bind("source", ProgramTensorView::host(&source, VERNON_DATA_F32, VERNON_ACCESS_READ, {1},
                                                                {sizeof(float)}, sizeof(float))));
    ASSERT_TRUE(bindings.bind("output", ProgramTensorView::host(&output, VERNON_DATA_F32, VERNON_ACCESS_WRITE, {1},
                                                                {sizeof(float)}, sizeof(float))));
    ProgramInvocation invocation(bindings);
    ProgramInvocationOptions options;
    options.checkpoint_memory_budget = 1U << 20;
    options.checkpoint_policy = "min_memory";
    options.retain_program_pullback = true;
    auto invocation_result = invocation.invoke(options);
    ASSERT_TRUE(invocation_result) << invocation_result.unwrap_err();
    auto pullback = invocation_result.unwrap().takePullback();
    ASSERT_TRUE(pullback) << pullback.unwrap_err();
    EXPECT_FLOAT_EQ(output, 9.0F);

    float seed = 1.0F;
    float gradient = 0.0F;
    std::vector<ProgramTensorView> cotangents{
        ProgramTensorView::host(&seed, VERNON_DATA_F32, VERNON_ACCESS_READ, {1}, {sizeof(float)}, sizeof(float))};
    std::vector<ProgramTensorView> gradients{
        ProgramTensorView::host(&gradient, VERNON_DATA_F32, VERNON_ACCESS_WRITE, {1}, {sizeof(float)}, sizeof(float))};
    auto applied = pullback.unwrap().apply(cotangents, gradients);
    ASSERT_TRUE(applied) << applied.unwrap_err();
    EXPECT_FLOAT_EQ(gradient, 6.0F);
}

TEST(ProgramRuntimeTest, ComposesProgramGraphAndRunsNodePullbacks) {
    asset::AssetServiceConfig config;
    config.addProvider<ProgramProvider>();
    ASSERT_TRUE(asset::AssetService::init(std::move(config)));
    AssetServiceGuard guard;

    auto provider = asset::AssetService::provider<ProgramProvider>();
    ASSERT_TRUE(provider) << provider.unwrap_err();
    const auto root = std::filesystem::path(VERNON_PROGRAM_TEST_ASSET_ROOT) / "cpu_square";
    ASSERT_TRUE(provider.unwrap().get().mount(root));
    auto asset = asset::AssetService::load<ProgramAsset>("tests/square");
    ASSERT_TRUE(asset) << asset.unwrap_err();

    auto graph_result = ProgramGraph::create(*asset.unwrap());
    ASSERT_TRUE(graph_result) << graph_result.unwrap_err();
    ProgramGraph graph = std::move(graph_result).unwrap();
    auto first_result = graph.add(*asset.unwrap());
    auto second_result = graph.add(*asset.unwrap());
    ASSERT_TRUE(first_result) << first_result.unwrap_err();
    ASSERT_TRUE(second_result) << second_result.unwrap_err();
    ProgramNode first = std::move(first_result).unwrap();
    ProgramNode second = std::move(second_result).unwrap();

    auto source = first.boundary(VERNON_PROGRAM_BOUNDARY_INPUT, "source");
    auto intermediate_output = first.boundary(VERNON_PROGRAM_BOUNDARY_OUTPUT, "output");
    auto intermediate_input = second.boundary(VERNON_PROGRAM_BOUNDARY_INPUT, "source");
    auto output = second.boundary(VERNON_PROGRAM_BOUNDARY_OUTPUT, "output");
    ASSERT_TRUE(source) << source.unwrap_err();
    ASSERT_TRUE(intermediate_output) << intermediate_output.unwrap_err();
    ASSERT_TRUE(intermediate_input) << intermediate_input.unwrap_err();
    ASSERT_TRUE(output) << output.unwrap_err();
    auto intermediate = graph.createValue(intermediate_output.unwrap());
    ASSERT_TRUE(intermediate) << intermediate.unwrap_err();
    ASSERT_TRUE(graph.connect(intermediate.unwrap(), intermediate_input.unwrap()));
    ASSERT_TRUE(graph.exportBoundary(source.unwrap(), "source"));
    ASSERT_TRUE(graph.exportBoundary(output.unwrap(), "output"));

    auto executable = graph.resolve();
    ASSERT_TRUE(executable) << executable.unwrap_err();
    EXPECT_FALSE(hasProgramAutodiff(*executable.unwrap()));

    float input_value = 3.0F;
    float output_value = 0.0F;
    ProgramBindingSet bindings(executable.unwrap());
    ASSERT_TRUE(bindings.bind("source", ProgramTensorView::host(&input_value, VERNON_DATA_F32, VERNON_ACCESS_READ, {1},
                                                                {sizeof(float)}, sizeof(float))));
    ASSERT_TRUE(bindings.bind("output", ProgramTensorView::host(&output_value, VERNON_DATA_F32, VERNON_ACCESS_WRITE,
                                                                {1}, {sizeof(float)}, sizeof(float))));
    ProgramInvocation invocation(bindings);
    ProgramInvocationOptions options;
    options.node_pullbacks = {first, second};
    auto invoked = invocation.invoke(options);
    ASSERT_TRUE(invoked) << invoked.unwrap_err();
    EXPECT_FLOAT_EQ(output_value, 81.0F);

    float output_seed = 1.0F;
    float intermediate_gradient = 0.0F;
    auto second_pullback = invoked.unwrap().takeNodePullback(second);
    ASSERT_TRUE(second_pullback) << second_pullback.unwrap_err();
    ASSERT_TRUE(second_pullback.unwrap().apply(
        {ProgramTensorView::host(&output_seed, VERNON_DATA_F32, VERNON_ACCESS_READ, {1}, {sizeof(float)},
                                 sizeof(float))},
        {ProgramTensorView::host(&intermediate_gradient, VERNON_DATA_F32, VERNON_ACCESS_WRITE, {1}, {sizeof(float)},
                                 sizeof(float))}));
    EXPECT_FLOAT_EQ(intermediate_gradient, 18.0F);

    float input_gradient = 0.0F;
    auto first_pullback = invoked.unwrap().takeNodePullback(first);
    ASSERT_TRUE(first_pullback) << first_pullback.unwrap_err();
    ASSERT_TRUE(first_pullback.unwrap().apply(
        {ProgramTensorView::host(&intermediate_gradient, VERNON_DATA_F32, VERNON_ACCESS_READ, {1}, {sizeof(float)},
                                 sizeof(float))},
        {ProgramTensorView::host(&input_gradient, VERNON_DATA_F32, VERNON_ACCESS_WRITE, {1}, {sizeof(float)},
                                 sizeof(float))}));
    EXPECT_FLOAT_EQ(input_gradient, 108.0F);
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

TEST(ProgramProviderTest, RegistrationIsOwnedByProgramModule) {
    asset::AssetServiceConfig config;
    ASSERT_TRUE(addProgramAssetProviders(config));
    ASSERT_EQ(config.providers.size(), 1);
    EXPECT_NE(dynamic_cast<ProgramProvider *>(config.providers.front().get()), nullptr);
}

TEST(ProgramProviderTest, IgnoresRetiredPipelineManifests) {
    const auto root = std::filesystem::path(testing::TempDir()) / "vernon_program_retired_bundle";
    std::filesystem::remove_all(root);
    ASSERT_TRUE(std::filesystem::create_directories(root));
    std::ofstream(root / "pipeline.bundle")
        << R"({"pipeline_bundle_schema_version":1,"type":"vernon_pipeline_bundle"})";

    ProgramProvider provider;
    ASSERT_TRUE(provider.initialize());
    ASSERT_TRUE(provider.mount(root));
    EXPECT_FALSE(provider.load(asset::AssetId("pipelines/legacy")));
    provider.shutdown();
    std::filesystem::remove_all(root);
}

} // namespace
} // namespace vernon::program

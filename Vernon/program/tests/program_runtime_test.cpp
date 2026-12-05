#include "asset/asset_service.h"
#include "program/core/program_binding.h"
#include "program/core/program_graph.h"
#include "program/core/program_invocation.h"
#include "program/core/program_provider.h"
#include "program/core/program_schedule.h"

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

Result<Unit, std::string> callOnce(ProgramInvocation &invocation, ProgramSchedule &schedule) {
    auto called = invocation.call(schedule);
    if (!called) {
        return Err(std::move(called).unwrap_err());
    }
    return called.unwrap().wait();
}

void invokeScaleProgram(const std::filesystem::path &root, VernonRuntimeBackend target) {
    const VernonRuntimeCapabilities capabilities = vernonRuntimeGetCapabilities(target);
    ASSERT_TRUE(capabilities.available) << toString(capabilities.diagnostic);
    ASSERT_TRUE(capabilities.supports_compute);

    asset::AssetServiceConfig config;
    config.addProvider<ProgramProvider>();
    ASSERT_TRUE(asset::AssetService::init(std::move(config)));
    AssetServiceGuard guard;

    auto provider = asset::AssetService::provider<ProgramProvider>();
    ASSERT_TRUE(provider) << provider.unwrap_err();
    ASSERT_TRUE(provider.unwrap().get().mount(root));
    const backend::DeviceRole role =
        target == VERNON_RUNTIME_CUDA ? backend::DeviceRole::Compute : backend::DeviceRole::Host;
    auto asset = provider.unwrap().get().load(asset::AssetId("tests/scale"), role);
    ASSERT_TRUE(asset) << asset.unwrap_err();
    auto executable = asset.unwrap()->resolve();
    ASSERT_TRUE(executable) << executable.unwrap_err();

    std::array<float, 4> values{1.0F, 2.0F, 3.0F, 4.0F};
    const ProgramTensorView tensor = ProgramTensorView::host(values.data(), VERNON_DATA_F32, VERNON_ACCESS_READ_WRITE,
                                                             {4}, {sizeof(float)}, sizeof(values));
    ProgramBindingSet bindings(executable.unwrap());
    // A CUDA kernel reads device memory only, so its values live in a buffer of its device.
    std::shared_ptr<VernonHalBuffer> buffer;
    if (target == VERNON_RUNTIME_CUDA) {
        VernonHalBufferDescriptor descriptor{};
        descriptor.struct_size = sizeof(descriptor);
        descriptor.size = sizeof(values);
        descriptor.usage = VERNON_HAL_BUFFER_STORAGE;
        descriptor.memory = VERNON_HAL_MEMORY_DEVICE;
        VernonHalBuffer *created = nullptr;
        ASSERT_EQ(vernonHalCreateBuffer(executable.unwrap()->device(), &descriptor, &created), VERNON_HAL_OK);
        buffer.reset(created, vernonHalDestroyBuffer);
        const VernonHalBufferWrite initial{0, values.data(), sizeof(values)};
        ASSERT_EQ(vernonHalBufferWrite(created, &initial, 1), VERNON_HAL_OK);
        ProgramBufferBinding binding;
        binding.buffer = created;
        binding.dtype = VERNON_DATA_F32;
        binding.access = VERNON_ACCESS_READ_WRITE;
        binding.shape = {4};
        binding.byte_strides = {sizeof(float)};
        binding.byte_size = sizeof(values);
        binding.retained_resource = buffer;
        ASSERT_TRUE(bindings.bind("values", binding));
    } else {
        ASSERT_TRUE(bindings.bind("values", tensor));
    }
    const auto scaled = [&]() {
        if (buffer != nullptr) {
            const VernonHalBufferRead region{0, values.data(), sizeof(values)};
            EXPECT_EQ(vernonHalBufferRead(buffer.get(), &region, 1), VERNON_HAL_OK);
        }
        return values;
    };
    ASSERT_TRUE(bindings.bind("factor", 3.0F));
    ASSERT_FALSE(bindings.bind("unknown", tensor));
    auto schedule = ProgramSchedule::link(executable.unwrap());
    ASSERT_TRUE(schedule) << schedule.unwrap_err();

    ProgramInvocation first(bindings);
    first.setComputeGrid(4);
    auto called = callOnce(first, *schedule.unwrap());
    ASSERT_TRUE(called) << called.unwrap_err();
    EXPECT_EQ(scaled(), (std::array<float, 4>{3.0F, 6.0F, 9.0F, 12.0F}));

    ASSERT_TRUE(bindings.update("factor", 2.0F));
    ProgramInvocation second(bindings);
    second.setComputeGrid(4);
    called = callOnce(second, *schedule.unwrap());
    ASSERT_TRUE(called) << called.unwrap_err();
    EXPECT_EQ(scaled(), (std::array<float, 4>{6.0F, 12.0F, 18.0F, 24.0F}));
}

#if defined(VERNON_HAS_CPU_PROGRAM_TEST_ASSET)
TEST(ProgramRuntimeTest, InvokesCpuProgramWithPersistentBindings) {
    invokeScaleProgram(std::filesystem::path(VERNON_PROGRAM_TEST_ASSET_ROOT) / "cpu", VERNON_RUNTIME_CPU);
}

TEST(ProgramRuntimeTest, ResolvesTypeVariantsAndBindsStructValues) {
    asset::AssetServiceConfig config;
    config.addProvider<ProgramProvider>();
    ASSERT_TRUE(asset::AssetService::init(std::move(config)));
    AssetServiceGuard guard;

    auto provider = asset::AssetService::provider<ProgramProvider>();
    ASSERT_TRUE(provider) << provider.unwrap_err();
    ASSERT_TRUE(provider.unwrap().get().mount(std::filesystem::path(VERNON_PROGRAM_TEST_ASSET_ROOT) / "cpu"));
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
    auto scaled_schedule = ProgramSchedule::link(scaled.unwrap());
    ASSERT_TRUE(scaled_schedule) << scaled_schedule.unwrap_err();
    ProgramInvocation first(bindings);
    first.setComputeGrid(3);
    auto called = callOnce(first, *scaled_schedule.unwrap());
    ASSERT_TRUE(called) << called.unwrap_err();
    EXPECT_EQ(values, (std::array<float, 3>{3.0F, 5.0F, 7.0F}));

    const std::array<float, 2> halve{0.5F, 0.0F};
    ASSERT_TRUE(bindings.updateValue("operator.affine", halve.data(), sizeof(halve)));
    EXPECT_FALSE(bindings.update("operator.affine", 1.0F));
    ProgramInvocation second(bindings);
    second.setComputeGrid(3);
    called = callOnce(second, *scaled_schedule.unwrap());
    ASSERT_TRUE(called) << called.unwrap_err();
    EXPECT_EQ(values, (std::array<float, 3>{1.5F, 2.5F, 3.5F}));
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
    auto clamped_schedule = ProgramSchedule::link(clamped.unwrap());
    ASSERT_TRUE(clamped_schedule) << clamped_schedule.unwrap_err();
    ProgramInvocation third(clamped_bindings);
    third.setComputeGrid(3);
    called = callOnce(third, *clamped_schedule.unwrap());
    ASSERT_TRUE(called) << called.unwrap_err();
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
    const auto root = std::filesystem::path(VERNON_PROGRAM_TEST_ASSET_ROOT) / "cpu";
    ASSERT_TRUE(provider.unwrap().get().mount(root));
    auto asset = asset::AssetService::load<ProgramAsset>("tests/square");
    ASSERT_TRUE(asset) << asset.unwrap_err();
    auto executable = asset.unwrap()->resolve();
    ASSERT_TRUE(executable) << executable.unwrap_err();
    auto schedule = ProgramVjpSchedule::link(executable.unwrap());
    ASSERT_TRUE(schedule) << schedule.unwrap_err();

    float source = 3.0F;
    float output = 0.0F;
    ProgramBindingSet bindings(executable.unwrap());
    ASSERT_TRUE(bindings.bind("source", ProgramTensorView::host(&source, VERNON_DATA_F32, VERNON_ACCESS_READ, {1},
                                                                {sizeof(float)}, sizeof(float))));
    ASSERT_TRUE(bindings.bind("output", ProgramTensorView::host(&output, VERNON_DATA_F32, VERNON_ACCESS_WRITE, {1},
                                                                {sizeof(float)}, sizeof(float))));
    ProgramInvocation invocation(bindings);
    auto pullback = invocation.call(*schedule.unwrap());
    ASSERT_TRUE(pullback) << pullback.unwrap_err();
    auto forward = pullback.unwrap().wait();
    ASSERT_TRUE(forward) << forward.unwrap_err();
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

TEST(ProgramRuntimeTest, ComposesProgramGraphAndRunsItsPullback) {
    asset::AssetServiceConfig config;
    config.addProvider<ProgramProvider>();
    ASSERT_TRUE(asset::AssetService::init(std::move(config)));
    AssetServiceGuard guard;

    auto provider = asset::AssetService::provider<ProgramProvider>();
    ASSERT_TRUE(provider) << provider.unwrap_err();
    const auto root = std::filesystem::path(VERNON_PROGRAM_TEST_ASSET_ROOT) / "cpu";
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

    float input_value = 3.0F;
    float output_value = 0.0F;
    ProgramBindingSet bindings(executable.unwrap());
    ASSERT_TRUE(bindings.bind("source", ProgramTensorView::host(&input_value, VERNON_DATA_F32, VERNON_ACCESS_READ, {1},
                                                                {sizeof(float)}, sizeof(float))));
    ASSERT_TRUE(bindings.bind("output", ProgramTensorView::host(&output_value, VERNON_DATA_F32, VERNON_ACCESS_WRITE,
                                                                {1}, {sizeof(float)}, sizeof(float))));
    auto schedule = ProgramSchedule::link(executable.unwrap());
    ASSERT_TRUE(schedule) << schedule.unwrap_err();
    ProgramInvocation invocation(bindings);
    auto called = callOnce(invocation, *schedule.unwrap());
    ASSERT_TRUE(called) << called.unwrap_err();
    EXPECT_FLOAT_EQ(output_value, 81.0F);

    // The graph's pullback chains its nodes' backward graphs: d(x^4)/dx = 4 * 27 at x = 3.
    output_value = 0.0F;
    auto vjp = ProgramVjpSchedule::link(executable.unwrap());
    ASSERT_TRUE(vjp) << vjp.unwrap_err();
    auto pullback = invocation.call(*vjp.unwrap());
    ASSERT_TRUE(pullback) << pullback.unwrap_err();
    auto forward = pullback.unwrap().wait();
    ASSERT_TRUE(forward) << forward.unwrap_err();
    EXPECT_FLOAT_EQ(output_value, 81.0F);

    float output_seed = 1.0F;
    float input_gradient = 0.0F;
    auto applied =
        pullback.unwrap().apply({ProgramTensorView::host(&output_seed, VERNON_DATA_F32, VERNON_ACCESS_READ, {1},
                                                         {sizeof(float)}, sizeof(float))},
                                {ProgramTensorView::host(&input_gradient, VERNON_DATA_F32, VERNON_ACCESS_WRITE, {1},
                                                         {sizeof(float)}, sizeof(float))});
    ASSERT_TRUE(applied) << applied.unwrap_err();
    EXPECT_FLOAT_EQ(input_gradient, 108.0F);
}
#endif

#if defined(VERNON_HAS_CUDA_RUNTIME)
TEST(ProgramRuntimeTest, InvokesCudaProgramWithPersistentBindings) {
    const VernonRuntimeCapabilities capabilities = vernonRuntimeGetCapabilities(VERNON_RUNTIME_CUDA);
    if (!capabilities.available) {
        GTEST_SKIP() << toString(capabilities.diagnostic);
    }
    invokeScaleProgram(std::filesystem::path(VERNON_PROGRAM_TEST_ASSET_ROOT) / "cuda", VERNON_RUNTIME_CUDA);
}
#endif

#if defined(VERNON_HAS_CPU_PROGRAM_TEST_ASSET)
TEST(ProgramProviderTest, ARootMountedAgainListsWhatWasCookedIntoItSince) {
    const auto root = std::filesystem::path(testing::TempDir()) / "vernon_program_remounted";
    std::filesystem::remove_all(root);
    std::filesystem::create_directories(root);
    ProgramProvider provider;
    ASSERT_TRUE(provider.initialize());
    ASSERT_TRUE(provider.mount(root));
    EXPECT_FALSE(provider.load(asset::AssetId("tests/scale"), backend::DeviceRole::Host));

    const auto scale = std::filesystem::path(VERNON_PROGRAM_TEST_ASSET_ROOT) / "cpu" / "tests" / "scale";
    std::filesystem::create_directories(root / "tests" / "scale");
    std::filesystem::copy(scale, root / "tests" / "scale", std::filesystem::copy_options::recursive);
    ASSERT_TRUE(provider.mount(root));
    ASSERT_TRUE(provider.mount(root)) << "a root mounted again lists each copy once";
    auto loaded = provider.load(asset::AssetId("tests/scale"), backend::DeviceRole::Host);
    ASSERT_TRUE(loaded) << loaded.unwrap_err();
    EXPECT_TRUE(provider.validate());
    provider.shutdown();
    std::filesystem::remove_all(root);
}

TEST(ProgramProviderTest, RejectsABundleMovedAwayFromItsId) {
    const auto root = std::filesystem::path(testing::TempDir()) / "vernon_program_moved_bundle";
    std::filesystem::remove_all(root);
    const auto moved = root / "tests" / "moved";
    std::filesystem::create_directories(moved);
    const auto scale = std::filesystem::path(VERNON_PROGRAM_TEST_ASSET_ROOT) / "cpu" / "tests" / "scale";
    std::filesystem::copy(scale / "artifacts", moved / "artifacts", std::filesystem::copy_options::recursive);
    std::filesystem::copy_file(scale / "scale.program.json", moved / "moved.program.json");

    ProgramProvider provider;
    ASSERT_TRUE(provider.initialize());
    ASSERT_TRUE(provider.mount(root));
    auto loaded = provider.load(asset::AssetId("tests/moved"));
    ASSERT_FALSE(loaded);
    EXPECT_NE(loaded.unwrap_err().find("holds the id 'tests/scale'"), std::string::npos) << loaded.unwrap_err();
    provider.shutdown();
    std::filesystem::remove_all(root);
}
#endif

TEST(ProgramProviderTest, MountsWithoutReadingItsBundles) {
    const auto root = std::filesystem::path(testing::TempDir()) / "vernon_program_unread_bundle";
    std::filesystem::remove_all(root);
    ASSERT_TRUE(std::filesystem::create_directories(root / "tests" / "broken"));
    std::ofstream(root / "tests" / "broken" / "broken.program.json") << "{}";
    std::ofstream(root / "tests" / "stray.program.json") << "{}";

    ProgramProvider provider;
    ASSERT_TRUE(provider.initialize());
    ASSERT_TRUE(provider.mount(root));
    auto broken = provider.load(asset::AssetId("tests/broken"));
    ASSERT_FALSE(broken);
    EXPECT_NE(broken.unwrap_err().find("Failed to inspect"), std::string::npos) << broken.unwrap_err();
    EXPECT_FALSE(provider.load(asset::AssetId("tests/stray")));
    provider.shutdown();
    std::filesystem::remove_all(root);
}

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

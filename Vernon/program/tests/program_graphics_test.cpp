#include "asset/asset_service.h"
#include "backends/device_buffer.h"
#include "backends/runtime.h"
#include "program/core/program_binding.h"
#include "program/core/program_invocation.h"
#include "program/core/program_provider.h"
#include "program/core/program_schedule.h"
#include "render/texture/texture.h"
#include "render/texture/texture_storage.h"
#include "testing/common.h"

#include <gtest/gtest.h>

#include <array>
#include <filesystem>
#include <vector>

namespace vernon {
namespace {

class ProgramGraphicsTest : public AppTestEnvironment {};

// Mounts each graphics target's copy of the test Programs; the provider loads the copy cooked for the running device.
void mountTestPrograms() {
    auto provider = asset::AssetService::provider<program::ProgramProvider>();
    ASSERT_TRUE(provider) << provider.unwrap_err();
    const std::filesystem::path graphics = std::filesystem::path(VERNON_PROGRAM_TEST_ASSET_ROOT) / "graphics";
    for (const std::filesystem::directory_entry &target : std::filesystem::directory_iterator(graphics)) {
        auto mounted = provider.unwrap().get().mount(target.path());
        ASSERT_TRUE(mounted) << mounted.unwrap_err();
    }
}

std::shared_ptr<program::ProgramExecutable> resolveTestProgram(const std::string &id) {
    auto asset = asset::AssetService::load<program::ProgramAsset>(id);
    EXPECT_TRUE(asset) << asset.unwrap_err();
    auto executable = asset.unwrap()->resolve();
    EXPECT_TRUE(executable) << executable.unwrap_err();
    return std::move(executable).unwrap();
}

class RecordedPassTest : public ProgramGraphicsTest {
protected:
    static constexpr std::array<f32, 6> full_triangle{-1.0F, -1.0F, 3.0F, -1.0F, -1.0F, 3.0F};

    void SetUp() override {
        ProgramGraphicsTest::SetUp();
        ASSERT_NO_FATAL_FAILURE(mountTestPrograms());
        pass_ = resolveTestProgram("tests/recorded_opaque");
        blended_ = resolveTestProgram("tests/recorded_blended");
        auto vertices = backend::DeviceBuffer::upload(full_triangle.data(), sizeof(full_triangle));
        ASSERT_TRUE(vertices) << vertices.unwrap_err();
        vertices_ = std::move(vertices).unwrap();
        render::Texture2DDescriptor descriptor;
        descriptor.size = {16, 16};
        descriptor.format = render::TextureFormat::RGBA8UNorm;
        descriptor.usage = render::TextureUsage::ColorAttachment | render::TextureUsage::TransferSource;
        ASSERT_TRUE(target_.createTexture(render::defaultResidentStorage(), descriptor, {}));
    }
    program::ProgramBufferBinding position() const { return program::table(vertices_, VERNON_DATA_F32, {3, 2}); }

    std::shared_ptr<const program::ProgramSealedBindingSet>
    tintSet(const std::shared_ptr<const program::ProgramGraphicsPipeline> &pipeline, std::array<f32, 4> tint) const {
        program::ProgramBindingSet bindings(pipeline->program());
        EXPECT_TRUE(bindings.bindValue("tint", tint.data(), sizeof(tint)));
        auto sealed = bindings.seal(pipeline);
        EXPECT_TRUE(sealed) << sealed.unwrap_err();
        return std::move(sealed).unwrap();
    }

    // Every parameter has an invocation binding; for per-draw ones it is the recording's initial binding.
    void bindInitial(program::ProgramBindingSet &bindings) const {
        EXPECT_TRUE(bindings.bind("position", position()));
        const std::array<f32, 4> initial_tint{0.0F, 0.0F, 1.0F, 1.0F};
        EXPECT_TRUE(bindings.bindValue("tint", initial_tint.data(), sizeof(initial_tint)));
    }

    // Clears the target to black, draws the recording into it and returns the center pixel (RGBA).
    std::array<u8, 4> render(program::ProgramGraphicsRecording recording,
                             program::ProgramGraphicsTelemetry &telemetry) {
        program::ProgramBindingSet bindings(pass_);
        bindInitial(bindings);
        auto recorded = program::ProgramRecording::create(bindings);
        EXPECT_TRUE(recorded) << recorded.unwrap_err();
        EXPECT_TRUE(recorded.unwrap()->record(std::move(recording)));
        return render(bindings, recorded.unwrap(), telemetry);
    }

    program::ProgramColorTargetBinding clearedTarget() const {
        auto view = target_.deviceViewHandle();
        EXPECT_TRUE(view) << view.unwrap_err();
        program::ProgramColorTargetBinding color;
        color.view = view.unwrap();
        color.extent = target_.descriptor().size;
        color.load_operation = program::ProgramAttachmentLoadOperation::Clear;
        color.retained_resource = std::make_shared<render::Texture2D>(target_);
        return color;
    }

    program::ProgramSchedule &schedule() {
        if (schedule_ == nullptr) {
            auto linked = program::ProgramSchedule::link(pass_);
            EXPECT_TRUE(linked) << linked.unwrap_err();
            schedule_ = std::move(linked).unwrap();
        }
        return *schedule_;
    }

    std::array<u8, 4> render(const program::ProgramBindingSet &bindings,
                             std::shared_ptr<program::ProgramRecording> recording,
                             program::ProgramGraphicsTelemetry &telemetry) {
        program::ProgramInvocation invocation(bindings);
        EXPECT_TRUE(invocation.target(clearedTarget()));
        EXPECT_TRUE(invocation.bindRecording(recording));
        auto called = invocation.call(schedule());
        EXPECT_TRUE(called) << called.unwrap_err();
        if (called) {
            auto waited = called.unwrap().wait();
            EXPECT_TRUE(waited) << waited.unwrap_err();
        }
        telemetry = recording->telemetry();
        auto captured = render::captureTexture(target_);
        EXPECT_TRUE(captured) << captured.unwrap_err();
        return std::move(captured).unwrap().atU8<4>(8, 8);
    }

    std::shared_ptr<program::ProgramExecutable> pass_;
    std::unique_ptr<program::ProgramSchedule> schedule_;
    std::shared_ptr<program::ProgramExecutable> blended_;
    std::shared_ptr<backend::DeviceBuffer> vertices_;
    render::Texture2D target_;
};

TEST_F(RecordedPassTest, InterleavedPipelinesFollowRecordingOrder) {
    auto opaque = program::ProgramGraphicsPipeline::create(pass_);
    ASSERT_TRUE(opaque) << opaque.unwrap_err();
    auto blended = program::ProgramGraphicsPipeline::create(pass_, 0, blended_);
    ASSERT_TRUE(blended) << blended.unwrap_err();
    const auto opaque_pipeline = opaque.unwrap();
    const auto blended_pipeline = blended.unwrap();

    program::ProgramBindingSet geometry_bindings(pass_);
    ASSERT_TRUE(geometry_bindings.bind("position", position()));
    auto geometry = geometry_bindings.seal(opaque_pipeline);
    ASSERT_TRUE(geometry) << geometry.unwrap_err();
    const auto red = tintSet(opaque_pipeline, {1.0F, 0.0F, 0.0F, 1.0F});
    const auto half_green = tintSet(blended_pipeline, {0.0F, 1.0F, 0.0F, 0.5F});

    // The geometry set, sealed for pipeline 0, also serves the blended pipeline.
    const auto record = [&](bool opaque_first) {
        program::ProgramGraphicsRecording recording;
        for (const bool draw_opaque : {opaque_first, !opaque_first}) {
            recording.bindPipeline(draw_opaque ? opaque_pipeline : blended_pipeline);
            recording.bindSet(geometry.unwrap());
            recording.bindSet(draw_opaque ? red : half_green);
            recording.draw({3});
        }
        return recording;
    };

    program::ProgramGraphicsTelemetry telemetry;
    const std::array<u8, 4> blended_over_red = render(record(true), telemetry);
    EXPECT_EQ(telemetry.render_scopes, 1U);
    EXPECT_EQ(telemetry.pipeline_binds, 2U);
    EXPECT_EQ(telemetry.set_binds, 4U);
    EXPECT_EQ(telemetry.draws, 2U);
    EXPECT_NEAR(blended_over_red[0], 128, 2);
    EXPECT_NEAR(blended_over_red[1], 128, 2);
    EXPECT_EQ(blended_over_red[2], 0);

    const std::array<u8, 4> red_over_blended = render(record(false), telemetry);
    EXPECT_EQ(red_over_blended[0], 255);
    EXPECT_EQ(red_over_blended[1], 0);
    EXPECT_EQ(red_over_blended[2], 0);
}

TEST_F(RecordedPassTest, RecordingPersistsAcrossInvocationsUntilItsCommandsChange) {
    auto opaque = program::ProgramGraphicsPipeline::create(pass_);
    ASSERT_TRUE(opaque) << opaque.unwrap_err();
    auto blended = program::ProgramGraphicsPipeline::create(pass_, 0, blended_);
    ASSERT_TRUE(blended) << blended.unwrap_err();
    const auto opaque_pipeline = opaque.unwrap();
    const auto blended_pipeline = blended.unwrap();
    program::ProgramBindingSet geometry_bindings(pass_);
    ASSERT_TRUE(geometry_bindings.bind("position", position()));
    auto geometry = geometry_bindings.seal(opaque_pipeline);
    ASSERT_TRUE(geometry) << geometry.unwrap_err();
    const auto red = tintSet(opaque_pipeline, {1.0F, 0.0F, 0.0F, 1.0F});
    const auto half_green = tintSet(blended_pipeline, {0.0F, 1.0F, 0.0F, 0.5F});
    const auto record = [&](bool opaque_first) {
        program::ProgramGraphicsRecording recording;
        for (const bool draw_opaque : {opaque_first, !opaque_first}) {
            recording.bindPipeline(draw_opaque ? opaque_pipeline : blended_pipeline);
            recording.bindSet(geometry.unwrap());
            recording.bindSet(draw_opaque ? red : half_green);
            recording.draw({3});
        }
        return recording;
    };

    program::ProgramBindingSet bindings(pass_);
    bindInitial(bindings);
    auto created = program::ProgramRecording::create(bindings);
    ASSERT_TRUE(created) << created.unwrap_err();
    const std::shared_ptr<program::ProgramRecording> recording = created.unwrap();
    ASSERT_TRUE(recording->record(record(true)));
    program::ProgramGraphicsTelemetry telemetry;
    const std::array<u8, 4> blended_over_red = render(bindings, recording, telemetry);
    EXPECT_NEAR(blended_over_red[1], 128, 2);
    EXPECT_EQ(render(bindings, recording, telemetry), blended_over_red);
    EXPECT_EQ(telemetry.draws, 2U);
    ASSERT_TRUE(recording->record(record(true)));
    EXPECT_EQ(render(bindings, recording, telemetry), blended_over_red);
    ASSERT_TRUE(recording->record(record(false)));
    const std::array<u8, 4> red_over_blended = render(bindings, recording, telemetry);
    EXPECT_EQ(red_over_blended[0], 255);
    EXPECT_EQ(red_over_blended[1], 0);

    program::ProgramBindingSet other(pass_);
    bindInitial(other);
    program::ProgramInvocation foreign(other);
    auto bound = foreign.bindRecording(recording);
    ASSERT_FALSE(bound);
    EXPECT_EQ(bound.unwrap_err(), "Program recording belongs to another binding set");
}

TEST_F(RecordedPassTest, SetDrawReplacesTheValuesOfOneDrawWithoutRecording) {
    auto created = program::ProgramGraphicsPipeline::create(pass_);
    ASSERT_TRUE(created) << created.unwrap_err();
    const auto pipeline = created.unwrap();
    program::ProgramBindingSet geometry_bindings(pass_);
    ASSERT_TRUE(geometry_bindings.bind("position", position()));
    auto geometry = geometry_bindings.seal(pipeline);
    ASSERT_TRUE(geometry) << geometry.unwrap_err();
    const std::vector<u32> triangle_indices{0, 1, 2};
    auto indices = backend::upload(triangle_indices, VERNON_HAL_BUFFER_INDEX);
    ASSERT_TRUE(indices) << indices.unwrap_err();
    auto other_indices = backend::upload(triangle_indices, VERNON_HAL_BUFFER_INDEX);
    ASSERT_TRUE(other_indices) << other_indices.unwrap_err();
    const auto indexed = [](const std::shared_ptr<backend::DeviceBuffer> &buffer, u32 instances) {
        program::ProgramIndexedDraw draw{{buffer->handle(), 0, buffer->byteSize(), 3, buffer}};
        draw.instance_count = instances;
        return draw;
    };
    program::ProgramGraphicsRecording commands;
    commands.bindPipeline(pipeline);
    commands.bindSet(geometry.unwrap());
    commands.bindSet(tintSet(pipeline, {1.0F, 0.0F, 0.0F, 1.0F}));
    const usize draw = commands.size();
    commands.drawIndexed(indexed(indices.unwrap(), 1));

    program::ProgramBindingSet bindings(pass_);
    bindInitial(bindings);
    auto recorded = program::ProgramRecording::create(bindings);
    ASSERT_TRUE(recorded) << recorded.unwrap_err();
    const std::shared_ptr<program::ProgramRecording> recording = recorded.unwrap();
    ASSERT_TRUE(recording->record(std::move(commands)));
    program::ProgramGraphicsTelemetry telemetry;
    const std::array<u8, 4> red = render(bindings, recording, telemetry);
    EXPECT_EQ(red[0], 255);
    EXPECT_EQ(telemetry.draws, 1U);

    ASSERT_TRUE(recording->setDraw(draw, indexed(indices.unwrap(), 0)));
    EXPECT_EQ(render(bindings, recording, telemetry)[0], 0);
    EXPECT_EQ(telemetry.draws, 0U);
    ASSERT_TRUE(recording->setDraw(draw, indexed(indices.unwrap(), 1)));
    EXPECT_EQ(render(bindings, recording, telemetry), red);
    EXPECT_EQ(recording->records(), 1U);

    auto not_a_draw = recording->setDraw(draw - 1, indexed(indices.unwrap(), 0));
    ASSERT_FALSE(not_a_draw);
    EXPECT_EQ(not_a_draw.unwrap_err(), "Program graphics command 2 is not an indexed draw");
    auto moved = recording->setDraw(draw, indexed(other_indices.unwrap(), 0));
    ASSERT_FALSE(moved);
    EXPECT_EQ(moved.unwrap_err(), "Program graphics draw 3 cannot change its index binding");
    EXPECT_EQ(render(bindings, recording, telemetry), red);
}

TEST_F(RecordedPassTest, DebugLabelsLeaveDrawsUnchangedAndMustBalance) {
    auto created = program::ProgramGraphicsPipeline::create(pass_);
    ASSERT_TRUE(created) << created.unwrap_err();
    const auto pipeline = created.unwrap();
    program::ProgramBindingSet geometry_bindings(pass_);
    ASSERT_TRUE(geometry_bindings.bind("position", position()));
    auto geometry = geometry_bindings.seal(pipeline);
    ASSERT_TRUE(geometry) << geometry.unwrap_err();
    const auto red = tintSet(pipeline, {1.0F, 0.0F, 0.0F, 1.0F});
    const auto record = [&](bool labelled, bool balanced) {
        program::ProgramGraphicsRecording recording;
        if (labelled)
            recording.pushDebugGroup("triangle");
        recording.bindPipeline(pipeline);
        recording.bindSet(geometry.unwrap());
        recording.bindSet(red);
        if (labelled)
            recording.insertDebugMarker("draw");
        recording.draw({3});
        if (labelled && balanced)
            recording.popDebugGroup();
        return recording;
    };

    program::ProgramGraphicsTelemetry telemetry;
    const std::array<u8, 4> plain = render(record(false, true), telemetry);
    const std::array<u8, 4> labelled = render(record(true, true), telemetry);
    EXPECT_EQ(telemetry.draws, 1U);
    EXPECT_EQ(labelled[0], 255);
    EXPECT_EQ(labelled, plain);

    program::ProgramBindingSet bindings(pass_);
    bindInitial(bindings);
    auto created_recording = program::ProgramRecording::create(bindings);
    ASSERT_TRUE(created_recording) << created_recording.unwrap_err();
    const std::shared_ptr<program::ProgramRecording> recording = created_recording.unwrap();
    auto unbalanced = recording->record(record(true, false));
    ASSERT_FALSE(unbalanced);
    EXPECT_EQ(unbalanced.unwrap_err(), "Program graphics recording leaves a debug group open");
    EXPECT_EQ(recording->passTable(), nullptr);
    program::ProgramGraphicsRecording popped;
    popped.popDebugGroup();
    auto underflow = recording->record(std::move(popped));
    ASSERT_FALSE(underflow);
    EXPECT_EQ(underflow.unwrap_err(), "Program graphics recording pops a debug group it did not push");
}

TEST_F(RecordedPassTest, RejectsMisuseBeforeTheRuntime) {
    auto blended = program::ProgramGraphicsPipeline::create(pass_, 0, blended_);
    ASSERT_TRUE(blended) << blended.unwrap_err();
    program::ProgramBindingSet pass_bindings(pass_);
    ASSERT_TRUE(pass_bindings.bind("position", position()));
    auto foreign = pass_bindings.seal(blended.unwrap());
    ASSERT_FALSE(foreign);
    EXPECT_EQ(foreign.unwrap_err(), "Program binding set seals only for a pipeline of its own Program");
    auto missing_node = program::ProgramGraphicsPipeline::create(pass_, 1);
    ASSERT_FALSE(missing_node);
    EXPECT_EQ(missing_node.unwrap_err(), "Program graphics node index is out of range");

    const std::array<f32, 4> tint{1.0F, 0.0F, 0.0F, 1.0F};
    ASSERT_TRUE(pass_bindings.bindValue("tint", tint.data(), sizeof(tint)));
    program::ProgramInvocation invocation(pass_bindings);
    ASSERT_TRUE(invocation.target(clearedTarget()));
    auto empty = program::ProgramRecording::create(pass_bindings);
    ASSERT_TRUE(empty) << empty.unwrap_err();
    ASSERT_TRUE(empty.unwrap()->record({}));
    ASSERT_TRUE(invocation.bindRecording(empty.unwrap()));
    ASSERT_TRUE(invocation.setVertexCount(3));
    auto both = invocation.call(schedule());
    ASSERT_FALSE(both);
    EXPECT_EQ(both.unwrap_err(), "Program graphics node has both a recording and a draw command");
}

TEST_F(ProgramGraphicsTest, LoadsAndInvokesGraphicsProgram) {
    ASSERT_NO_FATAL_FAILURE(mountTestPrograms());
    auto asset = asset::AssetService::load<program::ProgramAsset>("tests/triangle");
    ASSERT_TRUE(asset) << asset.unwrap_err();
    auto executable = asset.unwrap()->resolve();
    ASSERT_TRUE(executable) << executable.unwrap_err();

    const std::array<float, 6> positions{-0.75F, -0.75F, 0.75F, -0.75F, 0.0F, 0.75F};
    auto vertices = backend::DeviceBuffer::upload(positions.data(), sizeof(positions));
    ASSERT_TRUE(vertices) << vertices.unwrap_err();

    render::Texture2DDescriptor descriptor;
    descriptor.size = {32, 32};
    descriptor.format = render::TextureFormat::RGBA8UNorm;
    descriptor.usage = render::TextureUsage::ColorAttachment | render::TextureUsage::TransferSource;
    render::Texture2D target;
    ASSERT_TRUE(target.createTexture(render::defaultResidentStorage(), descriptor, {}));

    program::ProgramBindingSet bindings(executable.unwrap());
    program::ProgramBufferBinding position = program::table(vertices.unwrap(), VERNON_DATA_F32, {3, 2});
    position.access = VERNON_ACCESS_READ;
    ASSERT_TRUE(bindings.bind("position", position));
    ASSERT_TRUE(bindings.validate());
    ASSERT_FALSE(bindings.bind("missing", position));
    ASSERT_FALSE(bindings.bind("position", position));
    program::ProgramInvocation invocation(bindings);
    auto target_view = target.deviceViewHandle();
    ASSERT_TRUE(target_view) << target_view.unwrap_err();
    program::ProgramColorTargetBinding color_target;
    color_target.location = 0;
    color_target.view = target_view.unwrap();
    color_target.extent = target.descriptor().size;
    color_target.load_operation = program::ProgramAttachmentLoadOperation::Clear;
    color_target.clear_color = VernonClearColor{{0.0F, 0.5F, 0.0F, 1.0F}};
    color_target.retained_resource = std::make_shared<render::Texture2D>(target);
    ASSERT_TRUE(invocation.target(std::move(color_target)));
    ASSERT_TRUE(invocation.setVertexCount(3));
    auto schedule = program::ProgramSchedule::link(executable.unwrap());
    ASSERT_TRUE(schedule) << schedule.unwrap_err();
    auto called = invocation.call(*schedule.unwrap());
    ASSERT_TRUE(called) << called.unwrap_err();
    auto waited = called.unwrap().wait();
    ASSERT_TRUE(waited) << waited.unwrap_err();

    auto captured = render::captureTexture(target);
    ASSERT_TRUE(captured) << captured.unwrap_err();
    const render::Image pixels = std::move(captured).unwrap();
    const auto center = pixels.atU8<4>(16, 16);
    EXPECT_GT(center[0], 200);
    EXPECT_GT(center[3], 200);
    const auto corner = pixels.atU8<4>(0, 0);
    EXPECT_GT(corner[1], 100);
    // The triangle's base is along the bottom: row 0 is the top, at normalized device y = +1.
    EXPECT_GT(pixels.atU8<4>(26, 6)[0], 200);
    EXPECT_LT(pixels.atU8<4>(5, 6)[0], 50);
}

} // namespace
} // namespace vernon

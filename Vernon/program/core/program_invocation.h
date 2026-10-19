#ifndef VERNON_PROGRAM_INVOCATION_H
#define VERNON_PROGRAM_INVOCATION_H

#include "program/core/program_binding.h"
#include "program/core/program_graph.h"
#include "program/core/program_recording.h"

#include <array>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace vernon::program {

enum class ProgramAttachmentLoadOperation : u8 { Clear, Preserve, Discard };
enum class ProgramAttachmentStoreOperation : u8 { Preserve, Discard };

struct ProgramColorTargetBinding {
    u32 location{};
    VernonRhiImageView view{};
    std::array<u32, 2> extent{};
    ProgramAttachmentLoadOperation load_operation{ProgramAttachmentLoadOperation::Preserve};
    ProgramAttachmentStoreOperation store_operation{ProgramAttachmentStoreOperation::Preserve};
    /// The target format's component class selects the member: f32 for float and unorm, u32 for uint, i32 for sint.
    VernonClearColor clear_color{{0.0F, 0.0F, 0.0F, 1.0F}};
    std::shared_ptr<void> retained_resource;
};

struct ProgramDepthTargetBinding {
    VernonRhiImageView view{};
    std::array<u32, 2> extent{};
    ProgramAttachmentLoadOperation depth_load_operation{ProgramAttachmentLoadOperation::Preserve};
    ProgramAttachmentStoreOperation depth_store_operation{ProgramAttachmentStoreOperation::Preserve};
    f32 clear_depth{1.0F};
    ProgramAttachmentLoadOperation stencil_load_operation{ProgramAttachmentLoadOperation::Preserve};
    ProgramAttachmentStoreOperation stencil_store_operation{ProgramAttachmentStoreOperation::Preserve};
    u32 clear_stencil{};
    std::shared_ptr<void> retained_resource;
};

/// Asynchronous invocations return once their work is submitted; retained pullbacks require Wait.
enum class ProgramCompletion : u8 { Wait, Asynchronous };

struct ProgramInvocationOptions {
    std::optional<u64> checkpoint_memory_budget;
    std::string checkpoint_policy;
    bool retain_program_pullback{};
    std::vector<ProgramNode> node_pullbacks;
    ProgramCompletion completion{ProgramCompletion::Wait};
    /// Times each scope on the device, read through `ProgramSubmission::scopeTimings`, so it requires Asynchronous.
    bool timings{};
};

/// One run of consecutive Nodes timed on the device. Clocks of different device submissions are unrelated.
struct ProgramScopeTiming {
    VernonProgramNodeId first_node{};
    u32 node_count{};
    u32 device_submission{};
    u64 begin_nanoseconds{};
    u64 end_nanoseconds{};
};

/// The device work of one asynchronous invocation. Resources the invocation bound stay alive until it completes, so
/// their owners may release them earlier. Destroying a pending submission waits for it.
class ProgramSubmission {
public:
    ProgramSubmission(const ProgramSubmission &) = delete;
    ProgramSubmission &operator=(const ProgramSubmission &) = delete;
    ProgramSubmission(ProgramSubmission &&other) noexcept;
    ProgramSubmission &operator=(ProgramSubmission &&other) noexcept;
    ~ProgramSubmission();

    /// Polls without blocking; a failed submission is not pending.
    bool pending() const;
    /// Blocks until the work completes and reports a device failure as an error.
    Result<Unit, std::string> wait();
    /// The timed scopes in execution order once the work completed; empty when the invocation did not request
    /// `timings`, None when the device cannot time scopes.
    Result<Option<std::vector<ProgramScopeTiming>>, std::string> scopeTimings() const;

private:
    friend class ProgramInvocation;
    ProgramSubmission(SharedProgramRuntime runtime, VernonSubmission *submission);

    SharedProgramRuntime runtime_;
    VernonSubmission *submission_{};
};

struct PullbackApplyOptions {
    u64 maximum_temporary_bytes{std::numeric_limits<u64>::max()};
};

class ProgramPullback {
public:
    ProgramPullback(const ProgramPullback &) = delete;
    ProgramPullback &operator=(const ProgramPullback &) = delete;
    ProgramPullback(ProgramPullback &&other) noexcept;
    ProgramPullback &operator=(ProgramPullback &&other) noexcept;
    ~ProgramPullback();

    bool valid() const { return pullback_ != nullptr; }
    Result<Unit, std::string> apply(const std::vector<ProgramTensorView> &cotangents,
                                    const std::vector<ProgramTensorView> &gradients,
                                    const PullbackApplyOptions &options = {});

private:
    friend class ProgramInvocation;
    ProgramPullback(SharedProgramRuntime runtime, std::shared_ptr<ProgramExecutable> program, VernonPullback *pullback);

    SharedProgramRuntime runtime_;
    std::shared_ptr<ProgramExecutable> program_;
    VernonPullback *pullback_{};
};

class ProgramInvocationResult {
public:
    ProgramInvocationResult() = default;
    ProgramInvocationResult(const ProgramInvocationResult &) = delete;
    ProgramInvocationResult &operator=(const ProgramInvocationResult &) = delete;
    ProgramInvocationResult(ProgramInvocationResult &&) noexcept = default;
    ProgramInvocationResult &operator=(ProgramInvocationResult &&) noexcept = default;

    bool hasPullback() const { return pullback_.has_value(); }
    Result<ProgramPullback, std::string> takePullback();
    Result<ProgramPullback, std::string> takeNodePullback(const ProgramNode &node);
    /// The submission of an asynchronous invocation, taken once.
    Result<ProgramSubmission, std::string> takeSubmission();
    /// Counts of a graphics node the invocation recorded; None for a node that drew its bound draw command.
    Option<ProgramGraphicsTelemetry> graphicsTelemetry(usize graphics_node = 0) const;

private:
    friend class ProgramInvocation;
    std::optional<ProgramPullback> pullback_;
    std::vector<std::pair<VernonProgramNodeId, ProgramPullback>> node_pullbacks_;
    std::vector<Option<ProgramGraphicsTelemetry>> graphics_telemetry_;
    std::shared_ptr<ProgramGraphState> graph_state_;
    Option<ProgramSubmission> submission_;
};

class ProgramInvocation {
public:
    explicit ProgramInvocation(const ProgramBindingSet &bindings);
    ProgramInvocation(const ProgramInvocation &) = delete;
    ProgramInvocation &operator=(const ProgramInvocation &) = delete;
    ~ProgramInvocation();

    void setComputeGrid(u32 x, u32 y = 1, u32 z = 1) { grid_ = {x, y, z}; }
    Result<Unit, std::string> target(ProgramColorTargetBinding target, usize graphics_node = 0);
    Result<Unit, std::string> depthTarget(ProgramDepthTargetBinding target, usize graphics_node = 0);
    Result<Unit, std::string> setIndexBuffer(ProgramIndexBinding index, usize graphics_node = 0);
    Result<Unit, std::string> setIndexRange(u32 count, usize byte_offset = 0, usize graphics_node = 0);
    Result<Unit, std::string> setVertexCount(u32 count, usize graphics_node = 0);
    Result<Unit, std::string> setInstanceCount(u32 count, usize graphics_node = 0);
    /// Replaces the node's draw command with recorded draws, so the node's draw state must stay unset.
    Result<Unit, std::string> record(ProgramGraphicsRecording recording, usize graphics_node = 0);
    Result<ProgramInvocationResult, std::string> invoke(const ProgramInvocationOptions &options = {});

private:
    struct TargetRecord {
        std::shared_ptr<void> retained_resource;
        VernonColorAttachment attachment{};
        std::array<u32, 2> extent{};
    };

    struct DepthTargetRecord {
        std::shared_ptr<void> retained_resource;
        VernonDepthAttachment attachment{};
        std::array<u32, 2> extent{};
    };

    struct GraphicsState {
        std::vector<TargetRecord> targets;
        std::optional<DepthTargetRecord> depth_target;
        VernonIndexBinding index{};
        usize index_byte_size{};
        std::shared_ptr<void> retained_index;
        u32 vertex_count{};
        u32 instance_count{1};
        Option<ProgramGraphicsRecording> recording;
    };

    Result<std::vector<ProgramBindingSet::InvocationArgument>, std::string> invocationArguments();
    Result<GraphicsState *, std::string> graphicsState(usize graphics_node);
    VernonStatus recordGraphics(VernonProgramInvocation *invocation, VernonProgramNodeId node,
                                const ProgramGraphicsRecording &recording, std::vector<VernonGraphicsCommand> &commands,
                                std::vector<VernonIndexBinding> &indices) const;

    const ProgramBindingSet &bindings_;
    std::array<u32, 3> grid_{1, 1, 1};
    std::vector<GraphicsState> graphics_;
};

bool hasProgramAutodiff(const ProgramExecutable &program);

} // namespace vernon::program

#endif

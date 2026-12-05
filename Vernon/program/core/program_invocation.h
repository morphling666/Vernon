#ifndef VERNON_PROGRAM_INVOCATION_H
#define VERNON_PROGRAM_INVOCATION_H

#include "program/core/program_binding.h"
#include "program/core/program_graph.h"
#include "program/core/program_recording.h"

#include <VernonSchedule.h>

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
    const VernonHalImageView *view{};
    std::array<u32, 2> extent{};
    ProgramAttachmentLoadOperation load_operation{ProgramAttachmentLoadOperation::Preserve};
    ProgramAttachmentStoreOperation store_operation{ProgramAttachmentStoreOperation::Preserve};
    /// The target format's component class selects the member: f32 for float and unorm, u32 for uint, i32 for sint.
    VernonClearColor clear_color{{0.0F, 0.0F, 0.0F, 1.0F}};
    std::shared_ptr<void> retained_resource;
};

struct ProgramDepthTargetBinding {
    const VernonHalImageView *view{};
    std::array<u32, 2> extent{};
    ProgramAttachmentLoadOperation depth_load_operation{ProgramAttachmentLoadOperation::Preserve};
    ProgramAttachmentStoreOperation depth_store_operation{ProgramAttachmentStoreOperation::Preserve};
    f32 clear_depth{1.0F};
    ProgramAttachmentLoadOperation stencil_load_operation{ProgramAttachmentLoadOperation::Preserve};
    ProgramAttachmentStoreOperation stencil_store_operation{ProgramAttachmentStoreOperation::Preserve};
    u32 clear_stencil{};
    std::shared_ptr<void> retained_resource;
};

/// One run of consecutive Nodes timed on the device, in nanoseconds from the begin of the call's first run.
struct ProgramScopeTiming {
    VernonProgramNodeId first_node{};
    u32 node_count{};
    u64 begin_nanoseconds{};
    u64 end_nanoseconds{};
};

class ProgramSchedule;
class ProgramVjpSchedule;

/// The backward half of one call of a linked VJP. It keeps the call's residuals and what the call bound, which the
/// backward graph may read again, until it is destroyed; the forward call's outputs are ready once `wait` returns.
class ProgramPullback {
public:
    ProgramPullback(const ProgramPullback &) = delete;
    ProgramPullback &operator=(const ProgramPullback &) = delete;
    ProgramPullback(ProgramPullback &&other) noexcept;
    ProgramPullback &operator=(ProgramPullback &&other) noexcept;
    ~ProgramPullback();

    /// Blocks until the forward call completes and reports a device failure as an error.
    Result<Unit, std::string> wait();
    /// Runs the backward graph with a cotangent per differentiated output and a gradient per differentiated input,
    /// each in the order of the Program's boundary slots, and waits for it.
    Result<Unit, std::string> apply(const std::vector<ProgramTensorView> &cotangents,
                                    const std::vector<ProgramTensorView> &gradients);

private:
    friend class ProgramInvocation;
    ProgramPullback(ProgramVjpSchedule *schedule, VernonScheduleResiduals *residuals, u64 point,
                    std::vector<std::shared_ptr<const void>> retained);
    void release();

    ProgramVjpSchedule *schedule_{};
    VernonScheduleResiduals *residuals_{};
    u64 point_{};
    std::vector<std::shared_ptr<const void>> retained_;
};

/// One call of a linked schedule. It retains what the call bound until `wait` returns or it is destroyed, so its
/// owner keeps it while the device work may be pending.
class ProgramScheduleCall {
public:
    ProgramScheduleCall(const ProgramScheduleCall &) = delete;
    ProgramScheduleCall &operator=(const ProgramScheduleCall &) = delete;
    ProgramScheduleCall(ProgramScheduleCall &&other) noexcept;
    ProgramScheduleCall &operator=(ProgramScheduleCall &&other) noexcept;
    ~ProgramScheduleCall();

    /// Blocks until the call's device work completes and reports a device failure as an error.
    Result<Unit, std::string> wait();
    /// The call's point on the device timeline, which `ProgramSchedule::scopeTimings` reads once it was waited for.
    u64 point() const { return point_; }

private:
    friend class ProgramInvocation;
    ProgramScheduleCall(const ProgramSchedule *schedule, u64 point, std::vector<std::shared_ptr<const void>> retained);

    const ProgramSchedule *schedule_{};
    u64 point_{};
    std::vector<std::shared_ptr<const void>> retained_;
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
    /// Replaces the recording's node's draw command with its draws, so that node's draw state must stay unset. The
    /// recording must belong to this invocation's binding set.
    Result<Unit, std::string> bindRecording(std::shared_ptr<ProgramRecording> recording);
    /// Calls `schedule`, linked from this invocation's Program, with its arguments, targets, draws and recordings; a
    /// recording draws its pass table. The call completes asynchronously.
    Result<ProgramScheduleCall, std::string> call(ProgramSchedule &schedule);
    /// Calls the forward graph of `schedule`, linked from this invocation's compute Program, and returns its pullback.
    /// The call completes asynchronously; the bindings it read must stay unchanged until the pullback is destroyed.
    Result<ProgramPullback, std::string> call(ProgramVjpSchedule &schedule);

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
        std::shared_ptr<ProgramRecording> recording;
    };

    /// The compute record of a schedule whose ARGUMENT slots sit at `offsets`, by boundary slot, and what it binds.
    Result<std::vector<u8>, std::string> computeRecord(const std::vector<u8> &record_template,
                                                       const std::vector<u64> &offsets,
                                                       std::vector<std::shared_ptr<const void>> &retained);
    Result<GraphicsState *, std::string> graphicsState(usize graphics_node);

    const ProgramBindingSet &bindings_;
    std::array<u32, 3> grid_{1, 1, 1};
    std::vector<GraphicsState> graphics_;
};

} // namespace vernon::program

#endif

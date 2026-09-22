#ifndef VERNON_PROGRAM_INVOCATION_H
#define VERNON_PROGRAM_INVOCATION_H

#include "program/core/program_binding.h"
#include "program/core/program_graph.h"

#include <array>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace vernon::program {

struct ProgramIndexBinding {
    VernonRhiBuffer buffer{};
    usize byte_offset{};
    usize byte_size{};
    u32 index_count{};
    std::shared_ptr<void> retained_resource;
};

enum class ProgramAttachmentLoadOperation : u8 { Clear, Preserve, Discard };
enum class ProgramAttachmentStoreOperation : u8 { Preserve, Discard };

struct ProgramColorTargetBinding {
    u32 location{};
    VernonRhiImageView view{};
    std::array<u32, 2> extent{};
    ProgramAttachmentLoadOperation load_operation{ProgramAttachmentLoadOperation::Preserve};
    ProgramAttachmentStoreOperation store_operation{ProgramAttachmentStoreOperation::Preserve};
    std::array<f32, 4> clear_color{0.0F, 0.0F, 0.0F, 1.0F};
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

struct ProgramInvocationOptions {
    std::optional<u64> checkpoint_memory_budget;
    std::string checkpoint_policy;
    bool retain_program_pullback{};
    std::vector<ProgramNode> node_pullbacks;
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

private:
    friend class ProgramInvocation;
    std::optional<ProgramPullback> pullback_;
    std::vector<std::pair<VernonProgramNodeId, ProgramPullback>> node_pullbacks_;
    std::shared_ptr<ProgramGraphState> graph_state_;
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
    };

    Result<std::vector<ProgramBindingSet::InvocationArgument>, std::string> invocationArguments();
    Result<GraphicsState *, std::string> graphicsState(usize graphics_node);

    const ProgramBindingSet &bindings_;
    std::array<u32, 3> grid_{1, 1, 1};
    std::vector<GraphicsState> graphics_;
};

bool hasProgramAutodiff(const ProgramExecutable &program);

} // namespace vernon::program

#endif

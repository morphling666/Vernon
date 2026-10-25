#ifndef VERNON_PROGRAM_RECORDING_H
#define VERNON_PROGRAM_RECORDING_H

#include "program/core/program_binding.h"

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace vernon::program {

/// A Program prepared to draw inside one graphics node of a recorded pass (VernonDSL
/// `specs/program/recorded_draws.md`). Pipeline 0 is the node's own Stage and has no source.
class ProgramGraphicsPipeline {
public:
    /// `source` must be a resolved one-node graphics Program on the same runtime that conforms to the node.
    static Result<std::shared_ptr<const ProgramGraphicsPipeline>, std::string>
    create(std::shared_ptr<ProgramExecutable> pass, usize graphics_node = 0,
           std::shared_ptr<ProgramExecutable> source = nullptr);

    ProgramGraphicsPipeline(const ProgramGraphicsPipeline &) = delete;
    ProgramGraphicsPipeline &operator=(const ProgramGraphicsPipeline &) = delete;
    ~ProgramGraphicsPipeline();

    /// The Program whose parameters a binding set sealed for this pipeline binds.
    const std::shared_ptr<ProgramExecutable> &program() const { return source_ != nullptr ? source_ : pass_; }
    const std::shared_ptr<ProgramExecutable> &pass() const { return pass_; }
    VernonProgramNodeId node() const { return node_; }
    VernonGraphicsPipeline *native() const { return pipeline_; }

private:
    ProgramGraphicsPipeline(std::shared_ptr<ProgramExecutable> pass, std::shared_ptr<ProgramExecutable> source,
                            VernonProgramNodeId node, VernonGraphicsPipeline *pipeline);

    std::shared_ptr<ProgramExecutable> pass_;
    std::shared_ptr<ProgramExecutable> source_;
    VernonProgramNodeId node_{};
    VernonGraphicsPipeline *pipeline_{};
};

/// Immutable per-draw bindings produced by `ProgramBindingSet::seal`, which shares it. Host values are copied at seal;
/// device resources are referenced and retained.
class ProgramSealedBindingSet : public std::enable_shared_from_this<ProgramSealedBindingSet> {
public:
    ProgramSealedBindingSet(const ProgramSealedBindingSet &) = delete;
    ProgramSealedBindingSet &operator=(const ProgramSealedBindingSet &) = delete;
    ~ProgramSealedBindingSet();

    const std::shared_ptr<const ProgramGraphicsPipeline> &pipeline() const { return pipeline_; }
    const VernonBindingSet *native() const { return set_; }

private:
    friend class ProgramBindingSet;
    explicit ProgramSealedBindingSet(std::shared_ptr<const ProgramGraphicsPipeline> pipeline);

    std::shared_ptr<const ProgramGraphicsPipeline> pipeline_;
    VernonBindingSet *set_{};
    std::vector<std::vector<std::max_align_t>> host_values_;
    std::vector<std::shared_ptr<void>> retained_resources_;
};

struct ProgramIndexBinding {
    VernonRhiBuffer buffer{};
    usize byte_offset{};
    usize byte_size{};
    u32 index_count{};
    std::shared_ptr<void> retained_resource;
};

/// Whether both bind the same range of the same index buffer; the index count is a value of the draw.
inline bool sameIndexRange(const ProgramIndexBinding &left, const ProgramIndexBinding &right) {
    return left.buffer.index == right.buffer.index && left.buffer.generation == right.buffer.generation &&
           left.byte_offset == right.byte_offset && left.byte_size == right.byte_size &&
           left.retained_resource == right.retained_resource;
}

struct ProgramDraw {
    u32 vertex_count{};
    u32 instance_count{1};
    u32 first_instance{};
};

struct ProgramIndexedDraw {
    /// `index.index_count` indices are drawn, starting `first_index_byte_offset` bytes into the bound range.
    ProgramIndexBinding index;
    usize first_index_byte_offset{};
    i32 base_vertex{};
    u32 instance_count{1};
    u32 first_instance{};
};

/// The draws of one recorded graphics node, executed in recording order. Binding a set is sticky per parameter
/// across draws and pipeline switches; a per-draw parameter no set binds falls back to the invocation's binding.
class ProgramGraphicsRecording {
public:
    /// A null pipeline binds pipeline 0.
    void bindPipeline(std::shared_ptr<const ProgramGraphicsPipeline> pipeline);
    void bindSet(std::shared_ptr<const ProgramSealedBindingSet> set);
    /// x, y, width, height.
    void setViewport(std::array<u32, 4> rect);
    void setScissor(std::array<u32, 4> rect);
    void setStencilReference(u32 reference);
    void draw(const ProgramDraw &draw);
    void drawIndexed(ProgramIndexedDraw draw);
    /// Name the draws between them in capture tools and do not affect rendering. Pushes and pops must balance
    /// within the recording, or Execute fails with PROGRAM_RECORDING_INVALID.
    void pushDebugGroup(std::string label);
    void popDebugGroup();
    void insertDebugMarker(std::string label);

    /// The commands recorded so far, which is the index of the next one.
    usize size() const { return commands_.size(); }

private:
    friend class ProgramRecording;

    struct Command {
        VernonGraphicsCommandKind kind{};
        std::shared_ptr<const ProgramGraphicsPipeline> pipeline;
        std::shared_ptr<const ProgramSealedBindingSet> set;
        std::array<u32, 4> rect{};
        u32 stencil_reference{};
        ProgramDraw draw;
        Option<ProgramIndexedDraw> indexed_draw;
        std::string label;
    };

    std::vector<Command> commands_;
};

/// The recorded draws of one graphics node, kept across the invocations of one `ProgramBindingSet` that draw it
/// (VernonDSL `specs/runtime/stored_plans.md` section 4). Runtime validates the commands at the first invocation after
/// `record`, so a recording left unchanged across frames is validated once.
class ProgramRecording {
public:
    static Result<std::shared_ptr<ProgramRecording>, std::string> create(const ProgramBindingSet &bindings,
                                                                         usize graphics_node = 0);

    ProgramRecording(const ProgramRecording &) = delete;
    ProgramRecording &operator=(const ProgramRecording &) = delete;
    ~ProgramRecording();

    /// Replaces the commands, which Runtime validates again; on failure none remain. Neither this nor `setDraw` may
    /// overlap an invocation that draws the recording, while submitted invocations keep drawing what they were
    /// submitted with.
    Result<Unit, std::string> record(ProgramGraphicsRecording recording);
    /// Replaces the values of the indexed draw `command`, such as an instance count that culls it, keeping Runtime's
    /// validation and the commands it stored. The draw must keep its index binding; on failure it keeps its values.
    Result<Unit, std::string> setDraw(usize command, ProgramIndexedDraw draw);

    usize graphicsNode() const { return graphics_node_; }
    /// The `record`s so far.
    u64 records() const { return records_; }

private:
    friend class ProgramInvocation;

    ProgramRecording(std::shared_ptr<ProgramExecutable> program, VernonRuntimeContext *runtime,
                     const VernonProgramInstance *instance, usize graphics_node, VernonProgramNodeId node,
                     VernonGraphicsRecording *recording);

    /// `command` points into `index`.
    Result<Unit, std::string> native(const ProgramGraphicsRecording::Command &source, VernonGraphicsCommand &command,
                                     VernonIndexBinding &index) const;

    std::shared_ptr<ProgramExecutable> program_;
    VernonRuntimeContext *runtime_{};
    const VernonProgramInstance *instance_{};
    usize graphics_node_{};
    VernonProgramNodeId node_{};
    VernonGraphicsRecording *recording_{};
    u64 records_{};
    // Keeps the pipelines, sets and index buffers the native commands name alive.
    ProgramGraphicsRecording commands_;
};

struct ProgramGraphicsTelemetry {
    u64 render_scopes{};
    u64 pipeline_binds{};
    u64 set_binds{};
    u64 draws{};
};

} // namespace vernon::program

#endif

#ifndef VERNON_PROGRAM_SCHEDULE_H
#define VERNON_PROGRAM_SCHEDULE_H

#include "program/core/program_asset.h"
#include "program/core/program_invocation.h"

#include <VernonSchedule.h>

#include <memory>
#include <string>
#include <vector>

namespace vernon::program {

/// A resolved Program's forward graph linked once as a VernonDSL schedule (`specs/runtime/architecture_v2.md`
/// section 16.2): every call writes one record and encodes the graph's passes and dispatches from it, with no
/// per-call planning beyond the draws it names.
class ProgramSchedule {
public:
    /// The record offsets of a graphics node's slots.
    struct PassSlots {
        u64 render_pass{};
        u64 draw{};
        u64 dynamic{};
        u64 stream{};
        u64 table{};
    };

    static Result<std::unique_ptr<ProgramSchedule>, std::string> link(std::shared_ptr<ProgramExecutable> program);

    ProgramSchedule(const ProgramSchedule &) = delete;
    ProgramSchedule &operator=(const ProgramSchedule &) = delete;
    ~ProgramSchedule();

    const std::shared_ptr<ProgramExecutable> &program() const { return program_; }
    /// The record offset of the ARGUMENT slot of the parameter in boundary slot `slot`.
    Option<u64> argumentOffset(u32 slot) const;
    /// By boundary slot; UINT64_MAX for a slot that is no parameter.
    const std::vector<u64> &argumentOffsets() const { return argument_offsets_; }
    const PassSlots &pass(usize graphics_node) const { return passes_[graphics_node]; }
    usize recordSize() const { return template_.size(); }
    /// The record a call starts from: every slot's default.
    const std::vector<u8> &recordTemplate() const { return template_; }

    /// Encodes and submits one call from `record`, which it reads before returning; returns the call's timeline point.
    Result<u64, std::string> call(const std::vector<u8> &record);
    Result<Unit, std::string> wait(u64 point) const;
    /// Whether later calls time their render scopes and dispatches.
    Result<Unit, std::string> setTimings(bool enabled);
    /// The timed scopes of the call at `point`, in execution order, once it was waited for; None when the call was not
    /// timed or the device could not time it.
    Result<Option<std::vector<ProgramScopeTiming>>, std::string> scopeTimings(u64 point) const;

private:
    ProgramSchedule(std::shared_ptr<ProgramExecutable> program, VernonLinkedSchedule *schedule);

    std::shared_ptr<ProgramExecutable> program_;
    VernonRuntimeContext *runtime_{};
    VernonLinkedSchedule *schedule_{};
    // By boundary slot; UINT64_MAX for a slot that is no parameter.
    std::vector<u64> argument_offsets_;
    std::vector<PassSlots> passes_;
    std::vector<u8> template_;
};

/// A resolved compute Program's forward and backward graphs linked once (`vernonScheduleLinkVjp`): a call runs the
/// forward graph and returns a ProgramPullback, which runs the backward graph from the residuals the call kept.
class ProgramVjpSchedule {
public:
    static Result<std::unique_ptr<ProgramVjpSchedule>, std::string> link(std::shared_ptr<ProgramExecutable> program);

    ProgramVjpSchedule(const ProgramVjpSchedule &) = delete;
    ProgramVjpSchedule &operator=(const ProgramVjpSchedule &) = delete;
    ~ProgramVjpSchedule();

    const std::shared_ptr<ProgramExecutable> &program() const { return program_; }

private:
    friend class ProgramInvocation;
    friend class ProgramPullback;

    /// An ARGUMENT slot of the backward schedule: the parameter it differentiates and whether it takes the cotangent
    /// of an output or the gradient of an input.
    struct BackwardArgument {
        const ProgramParameter *primal{};
        bool cotangent{};
        u64 offset{};
    };

    ProgramVjpSchedule(std::shared_ptr<ProgramExecutable> program, VernonScheduleVjp *vjp);
    Result<u64, std::string> forward(const std::vector<u8> &record, VernonScheduleResiduals **residuals);
    Result<u64, std::string> backward(const std::vector<u8> &record, const VernonScheduleResiduals *residuals);
    Result<Unit, std::string> wait(u64 point) const;

    std::shared_ptr<ProgramExecutable> program_;
    VernonRuntimeContext *runtime_{};
    VernonScheduleVjp *vjp_{};
    std::vector<u8> forward_template_;
    /// By boundary slot; UINT64_MAX for a slot that is no parameter.
    std::vector<u64> forward_offsets_;
    std::vector<u8> backward_template_;
    std::vector<BackwardArgument> backward_arguments_;
};

} // namespace vernon::program

#endif

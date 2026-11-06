#include "program/core/program_schedule.h"

#include "program/core/program_runtime.h"

#include <algorithm>
#include <utility>

namespace vernon::program {
namespace {

std::string runtimeError(VernonRuntimeContext *runtime, const std::string &fallback) {
    const VernonStringView error = vernonRuntimeGetLastError(runtime);
    return error.data != nullptr && error.size != 0 ? std::string(error.data, error.size) : fallback;
}

/// The record offsets of the ARGUMENT slots of `linked` by the boundary slot each takes, and how many there are. A
/// schedule linked from several Programs lays out each one's arguments before its graphics slots, so arguments and
/// graphics slots interleave.
Result<usize, std::string> readArgumentOffsets(const VernonLinkedSchedule *linked, std::vector<u64> &offsets) {
    const VernonScheduleSlot *slots = vernonScheduleSlots(linked);
    const usize slot_count = vernonScheduleSlotCount(linked);
    usize count = 0;
    for (usize at = 0; at < slot_count; ++at) {
        if (slots[at].kind != VERNON_SCHEDULE_SLOT_ARGUMENT) {
            continue;
        }
        const u32 boundary = vernonScheduleSlotBoundary(linked, at);
        if (boundary == UINT32_MAX) {
            return Err("the schedule has an argument of no Program boundary slot");
        }
        if (offsets.size() <= boundary) {
            offsets.resize(boundary + 1, UINT64_MAX);
        }
        offsets[boundary] = slots[at].offset;
        ++count;
    }
    return Ok(count);
}

} // namespace

ProgramSchedule::ProgramSchedule(std::shared_ptr<ProgramExecutable> program, VernonLinkedSchedule *schedule)
    : program_(std::move(program)), runtime_(program_->runtime_->context()), schedule_(schedule) {}

ProgramSchedule::~ProgramSchedule() { vernonScheduleDestroy(schedule_); }

Result<std::unique_ptr<ProgramSchedule>, std::string>
ProgramSchedule::link(std::shared_ptr<ProgramExecutable> program) {
    if (program == nullptr) {
        return Err("Program schedule requires a resolved Program");
    }
    VernonScheduleProgramDescriptor descriptor{};
    descriptor.struct_size = sizeof(descriptor);
    descriptor.graph = {"forward", 7};
    descriptor.executable = program->native();
    VernonLinkedSchedule *linked = vernonScheduleLinkProgram(program->runtime_->context(), &descriptor);
    if (linked == nullptr) {
        return Err(runtimeError(program->runtime_->context(), "the Program does not link as a schedule"));
    }
    std::unique_ptr<ProgramSchedule> schedule(new ProgramSchedule(std::move(program), linked));

    const VernonScheduleSlot *slots = vernonScheduleSlots(linked);
    const usize slot_count = vernonScheduleSlotCount(linked);
    auto arguments = readArgumentOffsets(linked, schedule->argument_offsets_);
    if (!arguments) {
        return Err(std::move(arguments).unwrap_err());
    }
    for (const ProgramParameter &parameter : schedule->program_->parameters()) {
        if (!schedule->argumentOffset(parameter.slot)) {
            return Err("the schedule takes no argument for Program parameter '" + parameter.name + "'");
        }
    }
    constexpr VernonScheduleSlotKind pass_kinds[]{VERNON_SCHEDULE_SLOT_PASS, VERNON_SCHEDULE_SLOT_DRAW,
                                                  VERNON_SCHEDULE_SLOT_DYNAMIC, VERNON_SCHEDULE_SLOT_STREAM,
                                                  VERNON_SCHEDULE_SLOT_TABLE};
    usize at = 0;
    while (at < slot_count) {
        if (slots[at].kind == VERNON_SCHEDULE_SLOT_ARGUMENT) {
            ++at;
            continue;
        }
        if (slot_count - at < std::size(pass_kinds)) {
            return Err("the schedule's graphics slots are incomplete");
        }
        u64 offsets[std::size(pass_kinds)]{};
        for (usize kind = 0; kind < std::size(pass_kinds); ++kind, ++at) {
            if (slots[at].kind != static_cast<u32>(pass_kinds[kind])) {
                return Err("the schedule's graphics slots are out of order");
            }
            offsets[kind] = slots[at].offset;
        }
        schedule->passes_.push_back({offsets[0], offsets[1], offsets[2], offsets[3], offsets[4]});
    }
    if (schedule->passes_.size() != schedule->program_->graphicsNodeCount()) {
        return Err("the schedule's passes are not the Program's graphics nodes");
    }
    const u8 *record = vernonScheduleRecordTemplate(linked);
    schedule->template_.assign(record, record + vernonScheduleRecordSize(linked));
    return Ok(std::move(schedule));
}

Option<u64> ProgramSchedule::argumentOffset(u32 slot) const {
    if (slot >= argument_offsets_.size() || argument_offsets_[slot] == UINT64_MAX) {
        return none;
    }
    return argument_offsets_[slot];
}

Result<u64, std::string> ProgramSchedule::call(const std::vector<u8> &record) {
    u64 point = 0;
    if (vernonScheduleCall(schedule_, record.data(), record.size(), &point) != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_, "the Program schedule call failed"));
    }
    return Ok(point);
}

Result<Unit, std::string> ProgramSchedule::wait(u64 point) const {
    if (vernonScheduleWait(runtime_, point) != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_, "the Program schedule call failed on the device"));
    }
    return Ok(unit);
}

Result<Unit, std::string> ProgramSchedule::setTimings(bool enabled) {
    if (vernonScheduleSetTimings(schedule_, enabled ? 1U : 0U) != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_, "the Program schedule cannot time its calls"));
    }
    return Ok(unit);
}

Result<Option<std::vector<ProgramScopeTiming>>, std::string> ProgramSchedule::scopeTimings(u64 point) const {
    usize count = 0;
    VernonStatus status = vernonScheduleGetScopeTimings(schedule_, point, nullptr, 0, &count);
    std::vector<VernonScopeTiming> native(count);
    if (status == VERNON_STATUS_OK && count != 0) {
        status = vernonScheduleGetScopeTimings(schedule_, point, native.data(), native.size(), &count);
    }
    if (status == VERNON_STATUS_UNSUPPORTED_TARGET) {
        return Ok(Option<std::vector<ProgramScopeTiming>>(none));
    }
    if (status != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_, "the Program schedule call has no readable scope timings"));
    }
    std::vector<ProgramScopeTiming> timings;
    timings.reserve(native.size());
    for (const VernonScopeTiming &scope : native) {
        timings.push_back({scope.first_node, scope.node_count, scope.begin_nanoseconds, scope.end_nanoseconds});
    }
    return Ok(Option<std::vector<ProgramScopeTiming>>(std::move(timings)));
}

ProgramVjpSchedule::ProgramVjpSchedule(std::shared_ptr<ProgramExecutable> program, VernonScheduleVjp *vjp)
    : program_(std::move(program)), runtime_(program_->runtime_->context()), vjp_(vjp) {}

ProgramVjpSchedule::~ProgramVjpSchedule() { vernonScheduleVjpDestroy(vjp_); }

Result<std::unique_ptr<ProgramVjpSchedule>, std::string>
ProgramVjpSchedule::link(std::shared_ptr<ProgramExecutable> program) {
    if (program == nullptr) {
        return Err("Program VJP schedule requires a resolved Program");
    }
    VernonScheduleVjp *vjp = vernonScheduleLinkVjp(program->runtime_->context(), program->native());
    if (vjp == nullptr) {
        return Err(runtimeError(program->runtime_->context(), "the Program does not link as a VJP"));
    }
    std::unique_ptr<ProgramVjpSchedule> schedule(new ProgramVjpSchedule(std::move(program), vjp));
    const VernonLinkedSchedule *forward = vernonScheduleVjpSchedule(vjp, 0);
    auto arguments = readArgumentOffsets(forward, schedule->forward_offsets_);
    if (!arguments) {
        return Err(std::move(arguments).unwrap_err());
    }
    if (arguments.unwrap() != vernonScheduleSlotCount(forward)) {
        return Err("the forward schedule has slots other than its arguments");
    }
    const u8 *bytes = vernonScheduleRecordTemplate(forward);
    schedule->forward_template_.assign(bytes, bytes + vernonScheduleRecordSize(forward));
    const std::vector<ProgramParameter> &parameters = schedule->program_->parameters();
    for (const ProgramParameter &parameter : parameters) {
        if (parameter.slot >= schedule->forward_offsets_.size() ||
            schedule->forward_offsets_[parameter.slot] == UINT64_MAX) {
            return Err("the forward schedule takes no argument for Program parameter '" + parameter.name + "'");
        }
    }

    const VernonLinkedSchedule *backward = vernonScheduleVjpSchedule(vjp, 1);
    const VernonScheduleSlot *slots = vernonScheduleSlots(backward);
    for (usize at = 0; at < vernonScheduleSlotCount(backward); ++at) {
        const u32 boundary = vernonScheduleSlotBoundary(backward, at);
        const auto primal = std::find_if(parameters.begin(), parameters.end(),
                                         [&](const ProgramParameter &parameter) { return parameter.slot == boundary; });
        if (slots[at].kind != VERNON_SCHEDULE_SLOT_ARGUMENT || primal == parameters.end()) {
            return Err("the backward schedule has an argument of no Program parameter");
        }
        schedule->backward_arguments_.push_back(
            {&*primal, vernonScheduleVjpSlotRole(vjp, at) == VERNON_PROGRAM_BOUNDARY_COTANGENT, slots[at].offset});
    }
    bytes = vernonScheduleRecordTemplate(backward);
    schedule->backward_template_.assign(bytes, bytes + vernonScheduleRecordSize(backward));
    return Ok(std::move(schedule));
}

Result<u64, std::string> ProgramVjpSchedule::forward(const std::vector<u8> &record,
                                                     VernonScheduleResiduals **residuals) {
    u64 point = 0;
    if (vernonScheduleVjpForward(vjp_, record.data(), record.size(), residuals, &point) != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_, "the Program's forward schedule call failed"));
    }
    return Ok(point);
}

Result<u64, std::string> ProgramVjpSchedule::backward(const std::vector<u8> &record,
                                                      const VernonScheduleResiduals *residuals) {
    u64 point = 0;
    if (vernonScheduleVjpBackward(vjp_, record.data(), record.size(), residuals, &point) != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_, "the Program's backward schedule call failed"));
    }
    return Ok(point);
}

Result<Unit, std::string> ProgramVjpSchedule::wait(u64 point) const {
    if (vernonScheduleWait(runtime_, point) != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_, "the Program's VJP call failed on the device"));
    }
    return Ok(unit);
}

} // namespace vernon::program

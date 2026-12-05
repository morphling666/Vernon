#include "program/core/program_invocation.h"

#include "program/core/program_recording.h"
#include "program/core/program_schedule.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <utility>

namespace vernon::program {
namespace {

bool isGridParameter(const ProgramParameter &parameter) {
    return parameter.name == "__grid_x" || parameter.name == "__grid_y" || parameter.name == "__grid_z";
}

VernonRuntimeProviderLoadOperation nativeLoadOperation(ProgramAttachmentLoadOperation operation) {
    switch (operation) {
    case ProgramAttachmentLoadOperation::Clear:
        return VERNON_RUNTIME_PROVIDER_LOAD_CLEAR;
    case ProgramAttachmentLoadOperation::Preserve:
        return VERNON_RUNTIME_PROVIDER_LOAD_PRESERVE;
    case ProgramAttachmentLoadOperation::Discard:
        return VERNON_RUNTIME_PROVIDER_LOAD_DISCARD;
    }
    return VERNON_RUNTIME_PROVIDER_LOAD_PRESERVE;
}

VernonRuntimeProviderStoreOperation nativeStoreOperation(ProgramAttachmentStoreOperation operation) {
    return operation == ProgramAttachmentStoreOperation::Discard ? VERNON_RUNTIME_PROVIDER_STORE_DISCARD
                                                                 : VERNON_RUNTIME_PROVIDER_STORE_PRESERVE;
}

} // namespace

ProgramInvocation::ProgramInvocation(const ProgramBindingSet &bindings)
    : bindings_(bindings), graphics_(bindings.program_->graphicsNodeCount()) {}

ProgramInvocation::~ProgramInvocation() = default;

Result<ProgramInvocation::GraphicsState *, std::string> ProgramInvocation::graphicsState(usize graphics_node) {
    if (graphics_node >= graphics_.size()) {
        return Err("Program graphics node index is out of range");
    }
    return Ok(&graphics_[graphics_node]);
}

Result<Unit, std::string> ProgramInvocation::target(ProgramColorTargetBinding target, usize graphics_node) {
    auto state_result = graphicsState(graphics_node);
    if (!state_result) {
        return Err(std::move(state_result).unwrap_err());
    }
    if (target.view == nullptr || target.extent[0] == 0 || target.extent[1] == 0) {
        return Err("Program target is invalid");
    }
    auto reference = binding_detail::referenceImageView(bindings_.runtime_, target.view);
    if (!reference) {
        return Err(std::move(reference).unwrap_err());
    }
    TargetRecord record;
    record.retained_resource = std::move(target.retained_resource);
    record.attachment.location = target.location;
    record.attachment.view = reference.unwrap();
    record.attachment.load_operation = nativeLoadOperation(target.load_operation);
    record.attachment.store_operation = nativeStoreOperation(target.store_operation);
    record.attachment.clear_color = target.clear_color;
    record.extent = target.extent;
    GraphicsState *state = state_result.unwrap();
    if (state->depth_target && state->depth_target->extent != target.extent) {
        return Err("Program color and depth target extents do not match");
    }
    const auto mismatched = std::find_if(state->targets.begin(), state->targets.end(),
                                         [&](const TargetRecord &item) { return item.extent != target.extent; });
    if (mismatched != state->targets.end()) {
        return Err("Program color target extents do not match");
    }
    const auto existing = std::find_if(state->targets.begin(), state->targets.end(), [&](const TargetRecord &item) {
        return item.attachment.location == target.location;
    });
    if (existing == state->targets.end()) {
        state->targets.push_back(std::move(record));
    } else {
        *existing = std::move(record);
    }
    return Ok(unit);
}

Result<Unit, std::string> ProgramInvocation::depthTarget(ProgramDepthTargetBinding target, usize graphics_node) {
    auto state_result = graphicsState(graphics_node);
    if (!state_result) {
        return Err(std::move(state_result).unwrap_err());
    }
    if (target.view == nullptr || target.extent[0] == 0 || target.extent[1] == 0 ||
        !(target.clear_depth >= 0.0F && target.clear_depth <= 1.0F)) {
        return Err("Program depth target is invalid");
    }
    auto reference = binding_detail::referenceImageView(bindings_.runtime_, target.view);
    if (!reference) {
        return Err(std::move(reference).unwrap_err());
    }
    GraphicsState *state = state_result.unwrap();
    const auto mismatched = std::find_if(state->targets.begin(), state->targets.end(),
                                         [&](const TargetRecord &item) { return item.extent != target.extent; });
    if (mismatched != state->targets.end()) {
        return Err("Program color and depth target extents do not match");
    }
    DepthTargetRecord record;
    record.retained_resource = std::move(target.retained_resource);
    record.attachment.view = reference.unwrap();
    record.attachment.load_operation = nativeLoadOperation(target.depth_load_operation);
    record.attachment.store_operation = nativeStoreOperation(target.depth_store_operation);
    record.attachment.clear_depth = target.clear_depth;
    record.attachment.stencil_load_operation = nativeLoadOperation(target.stencil_load_operation);
    record.attachment.stencil_store_operation = nativeStoreOperation(target.stencil_store_operation);
    record.attachment.clear_stencil = target.clear_stencil;
    record.extent = target.extent;
    state->depth_target = std::move(record);
    return Ok(unit);
}

Result<Unit, std::string> ProgramInvocation::setIndexBuffer(ProgramIndexBinding index, usize graphics_node) {
    auto state_result = graphicsState(graphics_node);
    if (!state_result) {
        return Err(std::move(state_result).unwrap_err());
    }
    if (index.buffer == nullptr || index.index_count == 0 || index.byte_size == 0) {
        return Err("Program index buffer is invalid");
    }
    auto reference =
        binding_detail::referenceBuffer(bindings_.runtime_, index.buffer, index.byte_offset, index.byte_size);
    if (!reference) {
        return Err(std::move(reference).unwrap_err());
    }
    GraphicsState *state = state_result.unwrap();
    state->index = {};
    state->index.type = VERNON_INDEX_U32;
    state->index.index_count = index.index_count;
    state->index.resource = reference.unwrap();
    state->index_byte_size = index.byte_size;
    state->retained_index = std::move(index.retained_resource);
    return Ok(unit);
}

Result<Unit, std::string> ProgramInvocation::setIndexRange(u32 count, usize byte_offset, usize graphics_node) {
    auto state_result = graphicsState(graphics_node);
    if (!state_result) {
        return Err(std::move(state_result).unwrap_err());
    }
    GraphicsState *state = state_result.unwrap();
    if (state->index.resource.identity == 0 || count == 0 || byte_offset % sizeof(u32) != 0 ||
        byte_offset > state->index_byte_size ||
        static_cast<usize>(count) > (state->index_byte_size - byte_offset) / sizeof(u32)) {
        return Err("Program index range is invalid");
    }
    state->index.offset = byte_offset;
    state->index.index_count = count;
    return Ok(unit);
}

Result<Unit, std::string> ProgramInvocation::setVertexCount(u32 count, usize graphics_node) {
    auto state = graphicsState(graphics_node);
    if (!state) {
        return Err(std::move(state).unwrap_err());
    }
    state.unwrap()->vertex_count = count;
    return Ok(unit);
}

Result<Unit, std::string> ProgramInvocation::setInstanceCount(u32 count, usize graphics_node) {
    auto state = graphicsState(graphics_node);
    if (!state) {
        return Err(std::move(state).unwrap_err());
    }
    state.unwrap()->instance_count = count;
    return Ok(unit);
}

Result<Unit, std::string> ProgramInvocation::bindRecording(std::shared_ptr<ProgramRecording> recording) {
    if (recording == nullptr || recording->bindings_ != &bindings_) {
        return Err("Program recording belongs to another binding set");
    }
    auto state = graphicsState(recording->graphicsNode());
    if (!state) {
        return Err(std::move(state).unwrap_err());
    }
    state.unwrap()->recording = std::move(recording);
    return Ok(unit);
}

ProgramScheduleCall::ProgramScheduleCall(const ProgramSchedule *schedule, u64 point,
                                         std::vector<std::shared_ptr<const void>> retained)
    : schedule_(schedule), point_(point), retained_(std::move(retained)) {}

ProgramScheduleCall::ProgramScheduleCall(ProgramScheduleCall &&other) noexcept
    : schedule_(std::exchange(other.schedule_, nullptr)), point_(other.point_), retained_(std::move(other.retained_)) {}

ProgramScheduleCall &ProgramScheduleCall::operator=(ProgramScheduleCall &&other) noexcept {
    if (this != &other) {
        if (schedule_ != nullptr) {
            (void)wait();
        }
        schedule_ = std::exchange(other.schedule_, nullptr);
        point_ = other.point_;
        retained_ = std::move(other.retained_);
    }
    return *this;
}

ProgramScheduleCall::~ProgramScheduleCall() {
    if (schedule_ != nullptr) {
        (void)wait();
    }
}

Result<Unit, std::string> ProgramScheduleCall::wait() {
    if (schedule_ == nullptr) {
        return Ok(unit);
    }
    auto waited = schedule_->wait(point_);
    schedule_ = nullptr;
    retained_.clear();
    return waited;
}

Result<std::vector<u8>, std::string>
ProgramInvocation::computeRecord(const std::vector<u8> &record_template, const std::vector<u64> &offsets,
                                 std::vector<std::shared_ptr<const void>> &retained) {
    auto valid = bindings_.validate();
    if (!valid) {
        return Err(std::move(valid).unwrap_err());
    }
    const std::vector<ProgramParameter> &parameters = bindings_.program_->parameters();
    const auto bound = [&](u32 slot) -> const VernonProgramArgument * {
        return slot < bindings_.bindings_.size() && bindings_.bindings_[slot] ? &bindings_.bindings_[slot]->argument
                                                                              : nullptr;
    };
    std::vector<u8> record = record_template;
    for (const ProgramParameter &parameter : parameters) {
        if (parameter.slot >= offsets.size() || offsets[parameter.slot] == UINT64_MAX) {
            return Err("Program schedule has no slot for parameter '" + parameter.name + "'");
        }
        VernonProgramArgument argument{};
        if (const VernonProgramArgument *binding = bound(parameter.slot)) {
            argument = *binding;
        } else if (isGridParameter(parameter)) {
            const usize axis = parameter.name.back() == 'x' ? 0 : parameter.name.back() == 'y' ? 1 : 2;
            argument.slot = parameter.slot;
            argument.kind = VERNON_PROGRAM_TENSOR;
            argument.tensor.struct_size = sizeof(VernonTensorView);
            argument.tensor.storage = VERNON_TENSOR_HOST;
            argument.tensor.host_data = &grid_[axis];
            argument.tensor.element_layout = vernonRuntimeGetScalarValueLayout(VERNON_DATA_U32);
            argument.tensor.access = VERNON_ACCESS_READ;
            argument.tensor.byte_size = sizeof(u32);
        } else {
            // An output that republishes an input's Storage shares the input's name and takes its binding.
            const auto source = std::find_if(parameters.begin(), parameters.end(), [&](const ProgramParameter &other) {
                return other.name == parameter.name && other.kind == parameter.kind && bound(other.slot) != nullptr;
            });
            if (source == parameters.end()) {
                return Err("Program invocation has an unbound parameter: " + parameter.name);
            }
            argument = *bound(source->slot);
            argument.slot = parameter.slot;
            if (argument.kind == VERNON_PROGRAM_TENSOR) {
                argument.tensor.access = parameter.access;
            }
        }
        std::memcpy(record.data() + offsets[parameter.slot], &argument, sizeof(argument));
    }
    for (const auto &binding : bindings_.bindings_) {
        if (binding) {
            retained.insert(retained.end(), binding->retained_resources.begin(), binding->retained_resources.end());
        }
    }
    return Ok(std::move(record));
}

Result<ProgramScheduleCall, std::string> ProgramInvocation::call(ProgramSchedule &schedule) {
    if (schedule.program() != bindings_.program_) {
        return Err("Program schedule was linked from another Program");
    }
    std::vector<std::shared_ptr<const void>> retained;
    auto record_result = computeRecord(schedule.recordTemplate(), schedule.argumentOffsets(), retained);
    if (!record_result) {
        return Err(std::move(record_result).unwrap_err());
    }
    std::vector<u8> record = std::move(record_result).unwrap();

    struct Payload {
        std::vector<VernonColorAttachment> attachments;
        VernonDepthAttachment depth_attachment{};
        VernonRenderPass render_pass{};
    };
    // Reserved, so that the render passes the record points to stay put until the call returns.
    std::vector<Payload> payloads;
    payloads.reserve(graphics_.size());
    for (usize index = 0; index < graphics_.size(); ++index) {
        GraphicsState &state = graphics_[index];
        if (state.targets.empty() && !state.depth_target) {
            return Err("Program graphics node " + std::to_string(index) + " has no target");
        }
        if (state.recording &&
            (state.vertex_count != 0 || state.instance_count != 1 || state.index.resource.identity != 0)) {
            return Err("Program graphics node has both a recording and a draw command");
        }
        Payload &payload = payloads.emplace_back();
        for (const TargetRecord &target : state.targets) {
            payload.attachments.push_back(target.attachment);
            retained.push_back(target.retained_resource);
        }
        payload.render_pass.struct_size = sizeof(VernonRenderPass);
        payload.render_pass.color_attachments = payload.attachments.data();
        payload.render_pass.color_attachment_count = payload.attachments.size();
        if (state.depth_target) {
            payload.depth_attachment = state.depth_target->attachment;
            payload.render_pass.depth_attachment = &payload.depth_attachment;
            retained.push_back(state.depth_target->retained_resource);
        }
        const std::array<u32, 2> extent =
            state.targets.empty() ? state.depth_target->extent : state.targets.front().extent;
        payload.render_pass.render_area[2] = extent[0];
        payload.render_pass.render_area[3] = extent[1];
        const ProgramSchedule::PassSlots &slots = schedule.pass(index);
        const VernonRenderPass *render_pass = &payload.render_pass;
        std::memcpy(record.data() + slots.render_pass, &render_pass, sizeof(render_pass));
        if (state.recording) {
            std::shared_ptr<const ProgramPassTable> table = state.recording->passTable();
            if (table == nullptr) {
                return Err("Program recording has not been recorded");
            }
            const VernonSchedulePassTable *native = &table->table;
            std::memcpy(record.data() + slots.table, &native, sizeof(native));
            retained.push_back(std::move(table));
        } else {
            VernonDrawCommand draw{};
            draw.struct_size = sizeof(draw);
            draw.index_binding = state.index.resource.identity != 0 ? &state.index : nullptr;
            draw.vertex_count = state.vertex_count;
            draw.instance_count = state.instance_count;
            std::memcpy(record.data() + slots.draw, &draw, sizeof(draw));
            if (state.retained_index != nullptr) {
                retained.push_back(state.retained_index);
            }
        }
    }
    auto point = schedule.call(record);
    if (!point) {
        return Err(std::move(point).unwrap_err());
    }
    return Ok(ProgramScheduleCall(&schedule, point.unwrap(), std::move(retained)));
}

Result<ProgramPullback, std::string> ProgramInvocation::call(ProgramVjpSchedule &schedule) {
    if (schedule.program() != bindings_.program_) {
        return Err("Program VJP schedule was linked from another Program");
    }
    if (!graphics_.empty()) {
        return Err("a Program VJP schedule runs compute Programs only");
    }
    std::vector<std::shared_ptr<const void>> retained;
    auto record = computeRecord(schedule.forward_template_, schedule.forward_offsets_, retained);
    if (!record) {
        return Err(std::move(record).unwrap_err());
    }
    VernonScheduleResiduals *residuals = nullptr;
    auto point = schedule.forward(record.unwrap(), &residuals);
    if (!point) {
        return Err(std::move(point).unwrap_err());
    }
    return Ok(ProgramPullback(&schedule, residuals, point.unwrap(), std::move(retained)));
}

ProgramPullback::ProgramPullback(ProgramVjpSchedule *schedule, VernonScheduleResiduals *residuals, u64 point,
                                 std::vector<std::shared_ptr<const void>> retained)
    : schedule_(schedule), residuals_(residuals), point_(point), retained_(std::move(retained)) {}

ProgramPullback::ProgramPullback(ProgramPullback &&other) noexcept
    : schedule_(std::exchange(other.schedule_, nullptr)), residuals_(std::exchange(other.residuals_, nullptr)),
      point_(other.point_), retained_(std::move(other.retained_)) {}

ProgramPullback &ProgramPullback::operator=(ProgramPullback &&other) noexcept {
    if (this != &other) {
        release();
        schedule_ = std::exchange(other.schedule_, nullptr);
        residuals_ = std::exchange(other.residuals_, nullptr);
        point_ = other.point_;
        retained_ = std::move(other.retained_);
    }
    return *this;
}

ProgramPullback::~ProgramPullback() { release(); }

void ProgramPullback::release() {
    if (schedule_ == nullptr) {
        return;
    }
    // The device may still read the residual block and the retained bindings until the last call completes.
    (void)schedule_->wait(point_);
    vernonScheduleResidualsDestroy(residuals_);
    schedule_ = nullptr;
    residuals_ = nullptr;
    retained_.clear();
}

Result<Unit, std::string> ProgramPullback::wait() {
    if (schedule_ == nullptr) {
        return Err("Program pullback is not valid");
    }
    return schedule_->wait(point_);
}

Result<Unit, std::string> ProgramPullback::apply(const std::vector<ProgramTensorView> &cotangents,
                                                 const std::vector<ProgramTensorView> &gradients) {
    if (schedule_ == nullptr) {
        return Err("Program pullback is not valid");
    }
    std::vector<u8> record = schedule_->backward_template_;
    usize cotangent = 0;
    usize gradient = 0;
    for (const ProgramVjpSchedule::BackwardArgument &slot : schedule_->backward_arguments_) {
        const std::vector<ProgramTensorView> &views = slot.cotangent ? cotangents : gradients;
        usize &index = slot.cotangent ? cotangent : gradient;
        if (index == views.size()) {
            return Err(std::string("Program pullback takes more ") + (slot.cotangent ? "cotangents" : "gradients"));
        }
        const ProgramTensorView &view = views[index++];
        const ProgramParameter &primal = *slot.primal;
        const VernonValueAccess access = slot.cotangent ? VERNON_ACCESS_READ : VERNON_ACCESS_WRITE;
        if (primal.kind != VERNON_PROGRAM_TENSOR || view.host_data_ == nullptr || view.dtype_ != primal.dtype ||
            view.shape_.size() != view.byte_strides_.size() || view.byte_size_ == 0 || view.access_ != access ||
            view.shape_.size() != primal.static_shape.size()) {
            return Err("Program pullback view of '" + primal.name + "' does not match its parameter");
        }
        for (usize dimension = 0; dimension < view.shape_.size(); ++dimension) {
            if (primal.static_shape[dimension] != 0 && primal.static_shape[dimension] != view.shape_[dimension]) {
                return Err("Program pullback view of '" + primal.name + "' does not match its parameter's shape");
            }
        }
        VernonProgramArgument argument{};
        argument.slot = primal.slot;
        argument.kind = VERNON_PROGRAM_TENSOR;
        argument.tensor.struct_size = sizeof(VernonTensorView);
        argument.tensor.storage = VERNON_TENSOR_HOST;
        argument.tensor.host_data = view.host_data_;
        argument.tensor.element_layout = vernonRuntimeGetScalarValueLayout(view.dtype_);
        argument.tensor.access = view.access_;
        argument.tensor.rank = static_cast<u32>(view.shape_.size());
        argument.tensor.shape = view.shape_.empty() ? nullptr : view.shape_.data();
        argument.tensor.byte_strides = view.byte_strides_.empty() ? nullptr : view.byte_strides_.data();
        argument.tensor.byte_offset = view.byte_offset_;
        argument.tensor.byte_size = view.byte_size_;
        std::memcpy(record.data() + slot.offset, &argument, sizeof(argument));
    }
    if (cotangent != cotangents.size() || gradient != gradients.size()) {
        return Err("Program pullback takes a cotangent per differentiated output and a gradient per differentiated "
                   "input");
    }
    auto point = schedule_->backward(record, residuals_);
    if (!point) {
        return Err(std::move(point).unwrap_err());
    }
    point_ = point.unwrap();
    return schedule_->wait(point_);
}

} // namespace vernon::program

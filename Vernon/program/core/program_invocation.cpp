#include "program/core/program_invocation.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <utility>

namespace vernon::program {
namespace {

std::string runtimeError(VernonRuntimeContext *runtime, const std::string &fallback) {
    const VernonStringView error = vernonRuntimeGetLastError(runtime);
    return error.data != nullptr && error.size != 0 ? std::string(error.data, error.size) : fallback;
}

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

u32 floatBits(f32 value) {
    u32 result{};
    static_assert(sizeof(result) == sizeof(value));
    std::memcpy(&result, &value, sizeof(result));
    return result;
}

} // namespace

ProgramPullback::ProgramPullback(SharedProgramRuntime runtime, std::shared_ptr<ProgramExecutable> program,
                                 VernonPullback *pullback)
    : runtime_(std::move(runtime)), program_(std::move(program)), pullback_(pullback) {}

ProgramPullback::ProgramPullback(ProgramPullback &&other) noexcept
    : runtime_(std::move(other.runtime_)), program_(std::move(other.program_)),
      pullback_(std::exchange(other.pullback_, nullptr)) {}

ProgramPullback &ProgramPullback::operator=(ProgramPullback &&other) noexcept {
    if (this == &other) {
        return *this;
    }
    if (pullback_ != nullptr) {
        vernonProgramPullbackDestroy(pullback_);
    }
    runtime_ = std::move(other.runtime_);
    program_ = std::move(other.program_);
    pullback_ = std::exchange(other.pullback_, nullptr);
    return *this;
}

ProgramPullback::~ProgramPullback() {
    if (pullback_ != nullptr) {
        vernonProgramPullbackDestroy(pullback_);
    }
}

Result<Unit, std::string> ProgramPullback::apply(const std::vector<ProgramTensorView> &cotangents,
                                                 const std::vector<ProgramTensorView> &gradients,
                                                 const PullbackApplyOptions &options) {
    if (pullback_ == nullptr || program_ == nullptr) {
        return Err("Program pullback is not valid");
    }
    const auto appendBoundary = [&](VernonProgramBoundaryRole role, const std::vector<ProgramTensorView> &views,
                                    std::vector<VernonProgramArgument> &arguments) -> Result<Unit, std::string> {
        const usize count = vernonRuntimeProgramExecutableGetBoundaryCount(program_->native(), role);
        if (views.size() != count) {
            return Err("Program pullback boundary count does not match");
        }
        for (usize index = 0; index < count; ++index) {
            VernonProgramParameterView parameter{};
            if (vernonRuntimeProgramExecutableGetBoundaryByIndex(program_->native(), role, index, &parameter) !=
                VERNON_STATUS_OK) {
                return Err(runtimeError(runtime_->context(), "Failed to inspect Program pullback boundary"));
            }
            const ProgramTensorView &view = views[index];
            if (parameter.kind != VERNON_PROGRAM_TENSOR || view.host_data_ == nullptr ||
                view.shape_.size() != view.byte_strides_.size() || view.byte_size_ == 0 ||
                parameter.access != view.access_ || parameter.rank != view.shape_.size()) {
                return Err("Program pullback boundary layout does not match");
            }
            for (usize dimension = 0; dimension < view.shape_.size(); ++dimension) {
                if (parameter.static_shape[dimension] != 0 &&
                    parameter.static_shape[dimension] != view.shape_[dimension]) {
                    return Err("Program pullback boundary shape does not match");
                }
            }
            VernonProgramArgument argument{};
            argument.slot = parameter.slot;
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
            arguments.push_back(argument);
        }
        return Ok(unit);
    };

    std::vector<VernonProgramArgument> arguments;
    arguments.reserve(cotangents.size() + gradients.size());
    auto appended = appendBoundary(VERNON_PROGRAM_BOUNDARY_COTANGENT, cotangents, arguments);
    if (!appended) {
        return appended;
    }
    appended = appendBoundary(VERNON_PROGRAM_BOUNDARY_GRADIENT, gradients, arguments);
    if (!appended) {
        return appended;
    }
    VernonPullbackApplyOptions native_options{};
    native_options.struct_size = sizeof(native_options);
    native_options.abi_version = VERNON_PULLBACK_APPLY_OPTIONS_VERSION;
    native_options.maximum_temporary_bytes = options.maximum_temporary_bytes;
    if (vernonProgramPullbackApplyWithOptions(pullback_, arguments.data(), arguments.size(), &native_options,
                                              nullptr) != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_->context(), "Program pullback application failed"));
    }
    return Ok(unit);
}

Result<ProgramPullback, std::string> ProgramInvocationResult::takePullback() {
    if (!pullback_) {
        return Err("Program invocation has no program-level pullback");
    }
    ProgramPullback result = std::move(*pullback_);
    pullback_.reset();
    return Ok(std::move(result));
}

Result<ProgramPullback, std::string> ProgramInvocationResult::takeNodePullback(const ProgramNode &node) {
    if (graph_state_ == nullptr || node.owner_ != graph_state_) {
        return Err("Requested pullback node belongs to another Program graph");
    }
    const auto found = std::find_if(node_pullbacks_.begin(), node_pullbacks_.end(),
                                    [&](const auto &item) { return item.first == node.id(); });
    if (found == node_pullbacks_.end()) {
        return Err("Program invocation has no pullback for the requested node");
    }
    ProgramPullback result = std::move(found->second);
    node_pullbacks_.erase(found);
    return Ok(std::move(result));
}

Result<ProgramSubmission, std::string> ProgramInvocationResult::takeSubmission() {
    if (!submission_) {
        return Err("Program invocation has no submission to take; only asynchronous invocations hand one out");
    }
    ProgramSubmission submission = std::move(*submission_);
    submission_.reset();
    return Ok(std::move(submission));
}

ProgramSubmission::ProgramSubmission(SharedProgramRuntime runtime, VernonSubmission *submission)
    : runtime_(std::move(runtime)), submission_(submission) {}

ProgramSubmission::ProgramSubmission(ProgramSubmission &&other) noexcept
    : runtime_(std::move(other.runtime_)), submission_(std::exchange(other.submission_, nullptr)) {}

ProgramSubmission &ProgramSubmission::operator=(ProgramSubmission &&other) noexcept {
    if (this == &other) {
        return *this;
    }
    if (submission_ != nullptr) {
        vernonSubmissionDestroy(submission_);
    }
    runtime_ = std::move(other.runtime_);
    submission_ = std::exchange(other.submission_, nullptr);
    return *this;
}

ProgramSubmission::~ProgramSubmission() {
    if (submission_ != nullptr) {
        vernonSubmissionDestroy(submission_);
    }
}

bool ProgramSubmission::pending() const {
    VernonSubmissionState state = VERNON_SUBMISSION_FAILED;
    return submission_ != nullptr && vernonSubmissionGetState(submission_, &state) == VERNON_STATUS_OK &&
           state == VERNON_SUBMISSION_PENDING;
}

Result<Unit, std::string> ProgramSubmission::wait() {
    if (submission_ == nullptr) {
        return Err("Program submission is not valid");
    }
    if (vernonSubmissionWait(submission_) != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_->context(), "Program submission failed on the device"));
    }
    return Ok(unit);
}

Result<Option<std::vector<ProgramScopeTiming>>, std::string> ProgramSubmission::scopeTimings() const {
    if (submission_ == nullptr) {
        return Err("Program submission is not valid");
    }
    usize count = 0;
    VernonStatus status = vernonSubmissionGetScopeTimings(submission_, nullptr, 0, &count);
    std::vector<VernonScopeTiming> native(count);
    if (status == VERNON_STATUS_OK && count != 0) {
        status = vernonSubmissionGetScopeTimings(submission_, native.data(), native.size(), &count);
    }
    if (status == VERNON_STATUS_UNSUPPORTED_TARGET) {
        return Ok(Option<std::vector<ProgramScopeTiming>>(none));
    }
    if (status != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_->context(), "Program submission has no readable scope timings"));
    }
    std::vector<ProgramScopeTiming> timings;
    timings.reserve(native.size());
    for (const VernonScopeTiming &scope : native) {
        timings.push_back({scope.first_node, scope.node_count, scope.device_submission, scope.begin_nanoseconds,
                           scope.end_nanoseconds});
    }
    return Ok(Option<std::vector<ProgramScopeTiming>>(std::move(timings)));
}

Option<ProgramGraphicsTelemetry> ProgramInvocationResult::graphicsTelemetry(usize graphics_node) const {
    return graphics_node < graphics_telemetry_.size() ? graphics_telemetry_[graphics_node] : none;
}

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
    if (target.view.index == VERNON_RHI_INVALID_HANDLE_INDEX || target.extent[0] == 0 || target.extent[1] == 0) {
        return Err("Program target is invalid");
    }
    VernonRuntimeProviderResourceReference reference{};
    if (vernonRuntimeReferenceRhiImageView(bindings_.runtime_, target.view, &reference) != VERNON_STATUS_OK) {
        return Err(runtimeError(bindings_.runtime_, "Program target belongs to another device"));
    }
    TargetRecord record;
    record.retained_resource = std::move(target.retained_resource);
    record.attachment.location = target.location;
    record.attachment.view = reference;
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
    if (target.view.index == VERNON_RHI_INVALID_HANDLE_INDEX || target.extent[0] == 0 || target.extent[1] == 0 ||
        !(target.clear_depth >= 0.0F && target.clear_depth <= 1.0F)) {
        return Err("Program depth target is invalid");
    }
    VernonRuntimeProviderResourceReference reference{};
    if (vernonRuntimeReferenceRhiImageView(bindings_.runtime_, target.view, &reference) != VERNON_STATUS_OK) {
        return Err(runtimeError(bindings_.runtime_, "Program depth target belongs to another device"));
    }
    GraphicsState *state = state_result.unwrap();
    const auto mismatched = std::find_if(state->targets.begin(), state->targets.end(),
                                         [&](const TargetRecord &item) { return item.extent != target.extent; });
    if (mismatched != state->targets.end()) {
        return Err("Program color and depth target extents do not match");
    }
    DepthTargetRecord record;
    record.retained_resource = std::move(target.retained_resource);
    record.attachment.view = reference;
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
    if (index.buffer.index == VERNON_RHI_INVALID_HANDLE_INDEX || index.index_count == 0 || index.byte_size == 0) {
        return Err("Program index buffer is invalid");
    }
    GraphicsState *state = state_result.unwrap();
    state->index = {};
    state->index.type = VERNON_INDEX_U32;
    state->index.index_count = index.index_count;
    if (vernonRuntimeReferenceRhiBuffer(bindings_.runtime_, index.buffer, index.byte_offset, index.byte_size,
                                        &state->index.resource) != VERNON_STATUS_OK) {
        return Err(runtimeError(bindings_.runtime_, "Program index buffer belongs to another device"));
    }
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

Result<Unit, std::string> ProgramInvocation::record(ProgramGraphicsRecording recording, usize graphics_node) {
    auto state = graphicsState(graphics_node);
    if (!state) {
        return Err(std::move(state).unwrap_err());
    }
    const VernonProgramNodeId node = bindings_.program_->graphicsControls(graphics_node)->node;
    for (const ProgramGraphicsRecording::Command &command : recording.commands_) {
        if (command.kind == VERNON_GRAPHICS_COMMAND_BIND_PIPELINE && command.pipeline != nullptr &&
            (command.pipeline->pass() != bindings_.program_ || command.pipeline->node() != node)) {
            return Err("Program graphics recording binds a pipeline prepared for another node");
        }
        if (command.kind == VERNON_GRAPHICS_COMMAND_BIND_SET && command.set == nullptr) {
            return Err("Program graphics recording binds a null binding set");
        }
    }
    state.unwrap()->recording = std::move(recording);
    return Ok(unit);
}

VernonStatus ProgramInvocation::recordGraphics(VernonProgramInvocation *invocation, VernonProgramNodeId node,
                                               const ProgramGraphicsRecording &recording,
                                               std::vector<VernonGraphicsCommand> &commands,
                                               std::vector<VernonIndexBinding> &indices) const {
    commands.reserve(recording.commands_.size());
    indices.reserve(recording.commands_.size());
    for (const ProgramGraphicsRecording::Command &source : recording.commands_) {
        VernonGraphicsCommand &command = commands.emplace_back();
        command.kind = source.kind;
        switch (source.kind) {
        case VERNON_GRAPHICS_COMMAND_BIND_PIPELINE:
            command.pipeline = source.pipeline != nullptr ? source.pipeline->native() : nullptr;
            break;
        case VERNON_GRAPHICS_COMMAND_BIND_SET:
            command.binding_set = source.set->native();
            break;
        case VERNON_GRAPHICS_COMMAND_SET_VIEWPORT:
        case VERNON_GRAPHICS_COMMAND_SET_SCISSOR:
            std::copy(source.rect.begin(), source.rect.end(), command.rect);
            break;
        case VERNON_GRAPHICS_COMMAND_SET_STENCIL_REFERENCE:
            command.stencil_reference = source.stencil_reference;
            break;
        case VERNON_GRAPHICS_COMMAND_DRAW:
            command.draw.struct_size = sizeof(VernonDrawCommand);
            if (source.indexed_draw) {
                const ProgramIndexedDraw &indexed = *source.indexed_draw;
                VernonIndexBinding &index = indices.emplace_back();
                index.type = VERNON_INDEX_U32;
                index.offset = indexed.first_index_byte_offset;
                index.index_count = indexed.index.index_count;
                index.base_vertex = indexed.base_vertex;
                if (vernonRuntimeReferenceRhiBuffer(bindings_.runtime_, indexed.index.buffer, indexed.index.byte_offset,
                                                    indexed.index.byte_size, &index.resource) != VERNON_STATUS_OK) {
                    return VERNON_STATUS_INVALID_ARGUMENT;
                }
                command.draw.index_binding = &index;
                command.draw.instance_count = indexed.instance_count;
                command.draw.first_instance = indexed.first_instance;
            } else {
                command.draw.vertex_count = source.draw.vertex_count;
                command.draw.instance_count = source.draw.instance_count;
                command.draw.first_instance = source.draw.first_instance;
            }
            break;
        case VERNON_GRAPHICS_COMMAND_PUSH_DEBUG_GROUP:
        case VERNON_GRAPHICS_COMMAND_INSERT_DEBUG_MARKER:
            command.label = {source.label.data(), source.label.size()};
            break;
        case VERNON_GRAPHICS_COMMAND_POP_DEBUG_GROUP:
            break;
        }
    }
    return vernonRuntimeProgramInvocationRecordGraphics(invocation, node, commands.data(), commands.size(), nullptr, 0);
}

Result<std::vector<ProgramBindingSet::InvocationArgument>, std::string> ProgramInvocation::invocationArguments() {
    std::vector<ProgramBindingSet::InvocationArgument> arguments;
    arguments.reserve(bindings_.program_->parameters().size());
    for (const auto &binding : bindings_.bindings_) {
        if (binding) {
            arguments.push_back({binding->argument, binding->identity});
        }
    }
    for (const ProgramParameter &parameter : bindings_.program_->parameters()) {
        const bool already_bound = std::any_of(arguments.begin(), arguments.end(), [&](const auto &argument) {
            return argument.argument.slot == parameter.slot;
        });
        if (already_bound) {
            continue;
        }
        if (isGridParameter(parameter)) {
            const usize axis = parameter.name.back() == 'x' ? 0 : parameter.name.back() == 'y' ? 1 : 2;
            VernonProgramArgument argument{};
            argument.slot = parameter.slot;
            argument.kind = VERNON_PROGRAM_TENSOR;
            argument.tensor.struct_size = sizeof(VernonTensorView);
            argument.tensor.storage = VERNON_TENSOR_HOST;
            argument.tensor.host_data = &grid_[axis];
            argument.tensor.element_layout = vernonRuntimeGetScalarValueLayout(VERNON_DATA_U32);
            argument.tensor.access = VERNON_ACCESS_READ;
            argument.tensor.byte_size = sizeof(u32);
            const u64 grid_identity = (static_cast<u64>(axis) << 32) | grid_[axis];
            arguments.push_back({argument, {this, grid_identity}});
            continue;
        }
        const ProgramParameter *source_parameter = nullptr;
        const ProgramBindingSet::InvocationArgument *source_argument = nullptr;
        for (const auto &argument : arguments) {
            const auto found = std::find_if(
                bindings_.program_->parameters().begin(), bindings_.program_->parameters().end(),
                [&](const ProgramParameter &candidate) { return candidate.slot == argument.argument.slot; });
            if (found != bindings_.program_->parameters().end() && found->name == parameter.name) {
                source_parameter = &*found;
                source_argument = &argument;
                break;
            }
        }
        if (source_parameter != nullptr && source_argument != nullptr && source_parameter->kind == parameter.kind) {
            VernonProgramArgument alias = source_argument->argument;
            alias.slot = parameter.slot;
            if (alias.kind == VERNON_PROGRAM_TENSOR) {
                alias.tensor.access = parameter.access;
            }
            arguments.push_back({alias, source_argument->identity});
            continue;
        }
        return Err("Program invocation has an unbound parameter: " + parameter.name);
    }
    return Ok(std::move(arguments));
}

Result<ProgramInvocationResult, std::string> ProgramInvocation::invoke(const ProgramInvocationOptions &options) {
    auto valid = bindings_.validate();
    if (!valid) {
        return Err(std::move(valid).unwrap_err());
    }
    const bool asynchronous = options.completion == ProgramCompletion::Asynchronous;
    if (options.timings && !asynchronous) {
        return Err("Program invocation timings are read from its submission, so they require asynchronous completion");
    }
    for (const ProgramNode &node : options.node_pullbacks) {
        if (bindings_.program_->graph_state_ == nullptr || node.owner_ != bindings_.program_->graph_state_) {
            return Err("Requested pullback node does not belong to the invoked Program graph");
        }
    }
    auto arguments_result = invocationArguments();
    if (!arguments_result) {
        return Err(std::move(arguments_result).unwrap_err());
    }
    std::vector<ProgramBindingSet::InvocationArgument> arguments = std::move(arguments_result).unwrap();
    for (const GraphicsState &state : graphics_) {
        if (state.recording &&
            (state.vertex_count != 0 || state.instance_count != 1 || state.index.resource.identity != 0)) {
            return Err("Program graphics node has both a recording and a draw command");
        }
    }
    VernonProgramInvocation *invocation = vernonRuntimeProgramInstanceBeginInvocation(bindings_.instance_);
    if (invocation == nullptr) {
        return Err(runtimeError(bindings_.runtime_, "Failed to begin Program invocation"));
    }

    VernonStatus status = VERNON_STATUS_OK;
    if (options.checkpoint_memory_budget || !options.checkpoint_policy.empty()) {
        VernonProgramAutodiffInvocationOptions native_options{};
        native_options.struct_size = sizeof(native_options);
        native_options.abi_version = VERNON_PROGRAM_AUTODIFF_INVOCATION_OPTIONS_VERSION;
        native_options.has_checkpoint_memory_budget = options.checkpoint_memory_budget.has_value();
        native_options.checkpoint_memory_budget = options.checkpoint_memory_budget.value_or(0);
        native_options.checkpoint_policy = {options.checkpoint_policy.data(), options.checkpoint_policy.size()};
        status = vernonRuntimeProgramInvocationSetAutodiffOptions(invocation, &native_options);
    }
    if (status == VERNON_STATUS_OK && asynchronous) {
        VernonProgramInvocationOptions invocation_options{};
        invocation_options.struct_size = sizeof(invocation_options);
        invocation_options.abi_version = VERNON_PROGRAM_INVOCATION_OPTIONS_VERSION;
        invocation_options.completion_mode = VERNON_COMPLETION_ASYNCHRONOUS;
        invocation_options.timings = options.timings ? 1U : 0U;
        status = vernonRuntimeProgramInvocationSetOptions(invocation, &invocation_options);
    }
    for (const ProgramBindingSet::InvocationArgument &invocation_argument : arguments) {
        if (status != VERNON_STATUS_OK) {
            break;
        }
        const VernonProgramArgument &argument = invocation_argument.argument;
        const std::array<u64, 3> identity{
            argument.slot, static_cast<u64>(reinterpret_cast<std::uintptr_t>(invocation_argument.identity.owner)),
            invocation_argument.identity.revision};
        const VernonProgramBindingToken token{sizeof(VernonProgramBindingToken), identity.data(), sizeof(identity)};
        status = vernonRuntimeProgramInvocationBind(invocation, &token, &argument, nullptr, 0, 0);
    }

    struct NativeGraphicsPayload {
        std::vector<VernonColorAttachment> attachments;
        VernonDepthAttachment depth_attachment{};
        VernonRenderPass render_pass{};
        VernonDrawCommand draw{};
        VernonDynamicState dynamic{};
        std::vector<u64> render_identity;
        std::array<u64, 7> draw_identity{};
        std::vector<VernonGraphicsCommand> commands;
        // Reserved up front: `commands` point into it.
        std::vector<VernonIndexBinding> recorded_indices;
    };
    std::vector<NativeGraphicsPayload> native_graphics;
    native_graphics.reserve(graphics_.size());
    for (usize index = 0; status == VERNON_STATUS_OK && index < graphics_.size(); ++index) {
        GraphicsState &state = graphics_[index];
        if (state.targets.empty() && !state.depth_target) {
            status = VERNON_STATUS_INVALID_ARGUMENT;
            break;
        }
        native_graphics.emplace_back();
        NativeGraphicsPayload &payload = native_graphics.back();
        payload.attachments.reserve(state.targets.size());
        for (const TargetRecord &target : state.targets) {
            payload.attachments.push_back(target.attachment);
        }
        payload.render_pass.struct_size = sizeof(VernonRenderPass);
        payload.render_pass.color_attachments = payload.attachments.data();
        payload.render_pass.color_attachment_count = payload.attachments.size();
        if (state.depth_target) {
            payload.depth_attachment = state.depth_target->attachment;
            payload.render_pass.depth_attachment = &payload.depth_attachment;
        }
        const std::array<u32, 2> extent =
            state.targets.empty() ? state.depth_target->extent : state.targets.front().extent;
        payload.render_pass.render_area[2] = extent[0];
        payload.render_pass.render_area[3] = extent[1];
        payload.draw.struct_size = sizeof(VernonDrawCommand);
        payload.draw.index_binding = state.index.resource.identity != 0 ? &state.index : nullptr;
        payload.draw.vertex_count = state.vertex_count;
        payload.draw.instance_count = state.instance_count;
        payload.dynamic.struct_size = sizeof(VernonDynamicState);
        payload.dynamic.viewport[2] = extent[0];
        payload.dynamic.viewport[3] = extent[1];
        payload.dynamic.scissor[2] = extent[0];
        payload.dynamic.scissor[3] = extent[1];
        payload.render_identity = {static_cast<u64>(state.targets.size()), extent[0], extent[1]};
        for (const TargetRecord &target : state.targets) {
            payload.render_identity.push_back(target.attachment.location);
            payload.render_identity.push_back(target.attachment.view.identity);
            payload.render_identity.push_back(target.attachment.view.resource.value);
            payload.render_identity.push_back(target.attachment.load_operation);
            payload.render_identity.push_back(target.attachment.store_operation);
            for (u32 bits : target.attachment.clear_color.u32) {
                payload.render_identity.push_back(bits);
            }
        }
        payload.render_identity.push_back(state.depth_target.has_value());
        if (state.depth_target) {
            const VernonDepthAttachment &depth = payload.depth_attachment;
            payload.render_identity.push_back(depth.view.identity);
            payload.render_identity.push_back(depth.view.resource.value);
            payload.render_identity.push_back(depth.load_operation);
            payload.render_identity.push_back(depth.store_operation);
            payload.render_identity.push_back(floatBits(depth.clear_depth));
            payload.render_identity.push_back(depth.stencil_load_operation);
            payload.render_identity.push_back(depth.stencil_store_operation);
            payload.render_identity.push_back(depth.clear_stencil);
        }
        payload.draw_identity = {
            payload.draw.vertex_count,           payload.draw.instance_count, state.index.resource.identity,
            state.index.resource.resource.value, state.index.offset,          state.index.index_count,
            static_cast<u64>(state.index.type)};
        const VernonProgramGraphicsControlsView *controls = bindings_.program_->graphicsControls(index);
        const VernonProgramBindingToken render_token{sizeof(VernonProgramBindingToken), payload.render_identity.data(),
                                                     payload.render_identity.size() * sizeof(u64)};
        const VernonProgramBindingToken draw_token{sizeof(VernonProgramBindingToken), payload.draw_identity.data(),
                                                   sizeof(payload.draw_identity)};
        const VernonProgramBindingToken dynamic_token{sizeof(VernonProgramBindingToken), &payload.dynamic,
                                                      sizeof(payload.dynamic)};
        status = vernonRuntimeProgramInvocationBindRenderPass(invocation, controls->render_pass_control, &render_token,
                                                              &payload.render_pass, nullptr, 0);
        if (status == VERNON_STATUS_OK && !state.recording) {
            status = vernonRuntimeProgramInvocationBindDrawCommand(invocation, controls->draw_command_control,
                                                                   &draw_token, &payload.draw, nullptr);
        }
        if (status == VERNON_STATUS_OK) {
            status = vernonRuntimeProgramInvocationBindDynamicState(invocation, controls->dynamic_state_control,
                                                                    &dynamic_token, &payload.dynamic);
        }
        if (status == VERNON_STATUS_OK && state.recording) {
            status = recordGraphics(invocation, controls->node, *state.recording, payload.commands,
                                    payload.recorded_indices);
        }
    }

    const bool retain_pullbacks = options.retain_program_pullback || !options.node_pullbacks.empty();
    if (status == VERNON_STATUS_OK) {
        status = vernonRuntimeProgramInvocationExecute(invocation, retain_pullbacks, nullptr);
    }
    VernonPullback *program_pullback = nullptr;
    if (status == VERNON_STATUS_OK) {
        status = vernonRuntimeProgramInvocationCommit(invocation, &program_pullback);
    } else {
        vernonRuntimeProgramInvocationRollback(invocation);
    }

    ProgramInvocationResult result;
    result.graph_state_ = bindings_.program_->graph_state_;
    result.graphics_telemetry_.resize(graphics_.size());
    for (usize index = 0; status == VERNON_STATUS_OK && index < graphics_.size(); ++index) {
        if (!graphics_[index].recording) {
            continue;
        }
        VernonProgramGraphicsNodeTelemetry telemetry{};
        telemetry.struct_size = sizeof(telemetry);
        if (vernonRuntimeProgramInvocationGetGraphicsTelemetry(
                invocation, bindings_.program_->graphicsControls(index)->node, &telemetry) == VERNON_STATUS_OK) {
            result.graphics_telemetry_[index] = ProgramGraphicsTelemetry{
                telemetry.render_scopes, telemetry.pipeline_binds, telemetry.set_binds, telemetry.draws};
        }
    }
    if (status == VERNON_STATUS_OK && program_pullback != nullptr) {
        result.pullback_ = ProgramPullback(bindings_.runtime_state_, bindings_.program_, program_pullback);
    }
    for (const ProgramNode &node : options.node_pullbacks) {
        if (status != VERNON_STATUS_OK) {
            break;
        }
        VernonPullback *node_pullback = nullptr;
        status = vernonRuntimeProgramInvocationGetNodePullback(invocation, node.id_, &node_pullback);
        if (status == VERNON_STATUS_OK && node_pullback != nullptr) {
            const auto node_program = bindings_.program_->graph_state_->node_programs.find(node.id_);
            if (node_program == bindings_.program_->graph_state_->node_programs.end()) {
                vernonProgramPullbackDestroy(node_pullback);
                status = VERNON_STATUS_INVALID_ARGUMENT;
                break;
            }
            result.node_pullbacks_.push_back(
                {node.id_, ProgramPullback(bindings_.runtime_state_, node_program->second, node_pullback)});
        }
    }
    if (status == VERNON_STATUS_OK && asynchronous) {
        VernonSubmission *submission = nullptr;
        status = vernonRuntimeProgramInvocationTakeSubmission(invocation, &submission);
        if (status == VERNON_STATUS_OK) {
            result.submission_ = ProgramSubmission(bindings_.runtime_state_, submission);
        }
    }
    vernonRuntimeProgramInvocationDestroy(invocation);
    if (status != VERNON_STATUS_OK) {
        return Err(runtimeError(bindings_.runtime_, "Program invocation failed"));
    }
    return Ok(std::move(result));
}

bool hasProgramAutodiff(const ProgramExecutable &program) {
    return vernonRuntimeProgramExecutableHasProgramAutodiff(program.native()) != 0;
}

} // namespace vernon::program

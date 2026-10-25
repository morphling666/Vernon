#include "program/core/program_recording.h"

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <utility>
#include <vector>

namespace vernon::program {
namespace {

std::string runtimeError(VernonRuntimeContext *runtime, const std::string &fallback) {
    const VernonStringView error = vernonRuntimeGetLastError(runtime);
    return error.data != nullptr && error.size != 0 ? std::string(error.data, error.size) : fallback;
}

} // namespace

ProgramGraphicsPipeline::ProgramGraphicsPipeline(std::shared_ptr<ProgramExecutable> pass,
                                                 std::shared_ptr<ProgramExecutable> source, VernonProgramNodeId node,
                                                 VernonGraphicsPipeline *pipeline)
    : pass_(std::move(pass)), source_(std::move(source)), node_(node), pipeline_(pipeline) {}

ProgramGraphicsPipeline::~ProgramGraphicsPipeline() { vernonRuntimeGraphicsPipelineDestroy(pipeline_); }

Result<std::shared_ptr<const ProgramGraphicsPipeline>, std::string>
ProgramGraphicsPipeline::create(std::shared_ptr<ProgramExecutable> pass, usize graphics_node,
                                std::shared_ptr<ProgramExecutable> source) {
    if (pass == nullptr) {
        return Err("Program graphics pipeline requires a resolved pass Program");
    }
    if (source != nullptr && source->runtime_ != pass->runtime_) {
        return Err("Program graphics pipeline source belongs to a different runtime context");
    }
    const VernonProgramGraphicsControlsView *controls = pass->graphicsControls(graphics_node);
    if (controls == nullptr) {
        return Err("Program graphics node index is out of range");
    }
    VernonGraphicsPipeline *pipeline = nullptr;
    if (vernonRuntimeGraphicsPipelineCreate(pass->native(), controls->node,
                                            source != nullptr ? source->native() : nullptr,
                                            &pipeline) != VERNON_RUNTIME_OPERATION_OK) {
        return Err(runtimeError(pass->runtime_->context(), "Failed to create Program graphics pipeline"));
    }
    const VernonProgramNodeId node = controls->node;
    return Ok(std::shared_ptr<const ProgramGraphicsPipeline>(
        new ProgramGraphicsPipeline(std::move(pass), std::move(source), node, pipeline)));
}

ProgramSealedBindingSet::ProgramSealedBindingSet(std::shared_ptr<const ProgramGraphicsPipeline> pipeline)
    : pipeline_(std::move(pipeline)) {}

ProgramSealedBindingSet::~ProgramSealedBindingSet() { vernonRuntimeBindingSetDestroy(set_); }

Result<std::shared_ptr<const ProgramSealedBindingSet>, std::string>
ProgramBindingSet::seal(std::shared_ptr<const ProgramGraphicsPipeline> pipeline) const {
    auto valid = validate();
    if (!valid) {
        return Err(std::move(valid).unwrap_err());
    }
    if (pipeline == nullptr || pipeline->program() != program_) {
        return Err("Program binding set seals only for a pipeline of its own Program");
    }
    std::shared_ptr<ProgramSealedBindingSet> sealed(new ProgramSealedBindingSet(pipeline));
    if (vernonRuntimeBindingSetCreate(pipeline->native(), &sealed->set_) != VERNON_RUNTIME_OPERATION_OK) {
        return Err(runtimeError(runtime_, "Failed to create Program binding set"));
    }
    for (const auto &binding : bindings_) {
        if (!binding) {
            continue;
        }
        VernonProgramArgument argument = binding->argument;
        if (argument.kind == VERNON_PROGRAM_TENSOR && argument.tensor.storage == VERNON_TENSOR_HOST) {
            const usize byte_size = argument.tensor.byte_size;
            auto &copy = sealed->host_values_.emplace_back((byte_size + sizeof(std::max_align_t) - 1) /
                                                           sizeof(std::max_align_t));
            std::memcpy(copy.data(),
                        static_cast<const std::byte *>(argument.tensor.host_data) + argument.tensor.byte_offset,
                        byte_size);
            argument.tensor.host_data = copy.data();
            argument.tensor.byte_offset = 0;
        }
        if (vernonRuntimeBindingSetBind(sealed->set_, &argument, nullptr) != VERNON_STATUS_OK) {
            const ProgramParameter *parameter = parameters_by_slot_[argument.slot];
            return Err(runtimeError(runtime_, "Failed to bind Program binding set parameter: " + parameter->name));
        }
        sealed->retained_resources_.insert(sealed->retained_resources_.end(), binding->retained_resources.begin(),
                                           binding->retained_resources.end());
    }
    if (vernonRuntimeBindingSetSeal(sealed->set_) != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_, "Failed to seal Program binding set"));
    }
    return Ok(std::shared_ptr<const ProgramSealedBindingSet>(std::move(sealed)));
}

void ProgramGraphicsRecording::bindPipeline(std::shared_ptr<const ProgramGraphicsPipeline> pipeline) {
    Command command;
    command.kind = VERNON_GRAPHICS_COMMAND_BIND_PIPELINE;
    command.pipeline = std::move(pipeline);
    commands_.push_back(std::move(command));
}

void ProgramGraphicsRecording::bindSet(std::shared_ptr<const ProgramSealedBindingSet> set) {
    Command command;
    command.kind = VERNON_GRAPHICS_COMMAND_BIND_SET;
    command.set = std::move(set);
    commands_.push_back(std::move(command));
}

void ProgramGraphicsRecording::setViewport(std::array<u32, 4> rect) {
    Command command;
    command.kind = VERNON_GRAPHICS_COMMAND_SET_VIEWPORT;
    command.rect = rect;
    commands_.push_back(std::move(command));
}

void ProgramGraphicsRecording::setScissor(std::array<u32, 4> rect) {
    Command command;
    command.kind = VERNON_GRAPHICS_COMMAND_SET_SCISSOR;
    command.rect = rect;
    commands_.push_back(std::move(command));
}

void ProgramGraphicsRecording::setStencilReference(u32 reference) {
    Command command;
    command.kind = VERNON_GRAPHICS_COMMAND_SET_STENCIL_REFERENCE;
    command.stencil_reference = reference;
    commands_.push_back(std::move(command));
}

void ProgramGraphicsRecording::draw(const ProgramDraw &draw) {
    Command command;
    command.kind = VERNON_GRAPHICS_COMMAND_DRAW;
    command.draw = draw;
    commands_.push_back(std::move(command));
}

void ProgramGraphicsRecording::drawIndexed(ProgramIndexedDraw draw) {
    Command command;
    command.kind = VERNON_GRAPHICS_COMMAND_DRAW;
    command.indexed_draw = std::move(draw);
    commands_.push_back(std::move(command));
}

void ProgramGraphicsRecording::pushDebugGroup(std::string label) {
    Command command;
    command.kind = VERNON_GRAPHICS_COMMAND_PUSH_DEBUG_GROUP;
    command.label = std::move(label);
    commands_.push_back(std::move(command));
}

void ProgramGraphicsRecording::popDebugGroup() {
    Command command;
    command.kind = VERNON_GRAPHICS_COMMAND_POP_DEBUG_GROUP;
    commands_.push_back(std::move(command));
}

void ProgramGraphicsRecording::insertDebugMarker(std::string label) {
    Command command;
    command.kind = VERNON_GRAPHICS_COMMAND_INSERT_DEBUG_MARKER;
    command.label = std::move(label);
    commands_.push_back(std::move(command));
}

bool ProgramGraphicsRecording::sameStructure(const Command &left, const Command &right) {
    if (left.kind != right.kind) {
        return false;
    }
    switch (left.kind) {
    case VERNON_GRAPHICS_COMMAND_BIND_PIPELINE:
        return left.pipeline == right.pipeline;
    case VERNON_GRAPHICS_COMMAND_BIND_SET:
        return left.set == right.set;
    case VERNON_GRAPHICS_COMMAND_DRAW:
        if (left.indexed_draw.has_value() != right.indexed_draw.has_value()) {
            return false;
        }
        if (left.indexed_draw) {
            const ProgramIndexBinding &a = left.indexed_draw->index;
            const ProgramIndexBinding &b = right.indexed_draw->index;
            return a.buffer.index == b.buffer.index && a.buffer.generation == b.buffer.generation &&
                   a.byte_offset == b.byte_offset && a.byte_size == b.byte_size &&
                   a.retained_resource == b.retained_resource;
        }
        return true;
    case VERNON_GRAPHICS_COMMAND_PUSH_DEBUG_GROUP:
    case VERNON_GRAPHICS_COMMAND_INSERT_DEBUG_MARKER:
        return left.label == right.label;
    default:
        return true;
    }
}

bool ProgramGraphicsRecording::sameCommand(const Command &left, const Command &right) {
    if (!sameStructure(left, right)) {
        return false;
    }
    switch (left.kind) {
    case VERNON_GRAPHICS_COMMAND_SET_VIEWPORT:
    case VERNON_GRAPHICS_COMMAND_SET_SCISSOR:
        return left.rect == right.rect;
    case VERNON_GRAPHICS_COMMAND_SET_STENCIL_REFERENCE:
        return left.stencil_reference == right.stencil_reference;
    case VERNON_GRAPHICS_COMMAND_DRAW:
        if (left.indexed_draw) {
            const ProgramIndexedDraw &a = *left.indexed_draw;
            const ProgramIndexedDraw &b = *right.indexed_draw;
            return a.index.index_count == b.index.index_count &&
                   a.first_index_byte_offset == b.first_index_byte_offset && a.base_vertex == b.base_vertex &&
                   a.instance_count == b.instance_count && a.first_instance == b.first_instance;
        }
        return left.draw.vertex_count == right.draw.vertex_count &&
               left.draw.instance_count == right.draw.instance_count &&
               left.draw.first_instance == right.draw.first_instance;
    default:
        return true;
    }
}

ProgramRecording::ProgramRecording(std::shared_ptr<ProgramExecutable> program, VernonRuntimeContext *runtime,
                                   const VernonProgramInstance *instance, usize graphics_node, VernonProgramNodeId node,
                                   VernonGraphicsRecording *recording)
    : program_(std::move(program)), runtime_(runtime), instance_(instance), graphics_node_(graphics_node), node_(node),
      recording_(recording) {}

ProgramRecording::~ProgramRecording() { vernonRuntimeGraphicsRecordingDestroy(recording_); }

Result<std::shared_ptr<ProgramRecording>, std::string> ProgramRecording::create(const ProgramBindingSet &bindings,
                                                                                usize graphics_node) {
    if (bindings.instance_ == nullptr) {
        return Err("Program recording requires a valid binding set");
    }
    const VernonProgramGraphicsControlsView *controls = bindings.program_->graphicsControls(graphics_node);
    if (controls == nullptr) {
        return Err("Program graphics node index is out of range");
    }
    VernonGraphicsRecording *recording = nullptr;
    if (vernonRuntimeGraphicsRecordingCreate(bindings.instance_, controls->node, &recording) !=
        VERNON_RUNTIME_OPERATION_OK) {
        return Err(runtimeError(bindings.runtime_, "Failed to create Program graphics recording"));
    }
    return Ok(std::shared_ptr<ProgramRecording>(new ProgramRecording(
        bindings.program_, bindings.runtime_, bindings.instance_, graphics_node, controls->node, recording)));
}

Result<Unit, std::string> ProgramRecording::native(const ProgramGraphicsRecording::Command &source,
                                                   VernonGraphicsCommand &command, VernonIndexBinding &index) const {
    command = {};
    command.kind = source.kind;
    switch (source.kind) {
    case VERNON_GRAPHICS_COMMAND_BIND_PIPELINE:
        if (source.pipeline != nullptr && (source.pipeline->pass() != program_ || source.pipeline->node() != node_)) {
            return Err("Program graphics recording binds a pipeline prepared for another node");
        }
        command.pipeline = source.pipeline != nullptr ? source.pipeline->native() : nullptr;
        break;
    case VERNON_GRAPHICS_COMMAND_BIND_SET:
        if (source.set == nullptr) {
            return Err("Program graphics recording binds a null binding set");
        }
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
            index = {};
            index.type = VERNON_INDEX_U32;
            index.offset = indexed.first_index_byte_offset;
            index.index_count = indexed.index.index_count;
            index.base_vertex = indexed.base_vertex;
            if (vernonRuntimeReferenceRhiBuffer(runtime_, indexed.index.buffer, indexed.index.byte_offset,
                                                indexed.index.byte_size, &index.resource) != VERNON_STATUS_OK) {
                return Err(runtimeError(runtime_, "Failed to reference a Program index buffer"));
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
    return Ok(unit);
}

Result<Unit, std::string> ProgramRecording::record(ProgramGraphicsRecording recording) {
    const std::vector<ProgramGraphicsRecording::Command> &current = commands_.commands_;
    const std::vector<ProgramGraphicsRecording::Command> &next = recording.commands_;
    if (std::equal(current.begin(), current.end(), next.begin(), next.end(), ProgramGraphicsRecording::sameStructure)) {
        // Replacing only draw values and dynamic state keeps Runtime's validation and the commands it stored.
        for (usize at = 0; at < next.size(); ++at) {
            if (ProgramGraphicsRecording::sameCommand(current[at], next[at])) {
                continue;
            }
            VernonGraphicsCommand command;
            VernonIndexBinding index;
            auto converted = native(next[at], command, index);
            if (converted && vernonRuntimeGraphicsRecordingSetCommand(recording_, at, &command) != VERNON_STATUS_OK) {
                converted = Err(runtimeError(runtime_, "Failed to update a Program graphics command"));
            }
            if (!converted) {
                vernonRuntimeGraphicsRecordingReset(recording_);
                commands_ = {};
                return converted;
            }
        }
        commands_ = std::move(recording);
        return Ok(unit);
    }
    if (vernonRuntimeGraphicsRecordingReset(recording_) != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_, "Failed to reset Program graphics recording"));
    }
    commands_ = {};
    std::vector<VernonGraphicsCommand> commands(next.size());
    // `commands` point into it.
    std::vector<VernonIndexBinding> indices(next.size());
    for (usize at = 0; at < next.size(); ++at) {
        if (auto converted = native(next[at], commands[at], indices[at]); !converted) {
            return converted;
        }
    }
    if (vernonRuntimeGraphicsRecordingAppend(recording_, commands.data(), commands.size(), nullptr, 0) !=
        VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_, "Failed to record Program graphics commands"));
    }
    commands_ = std::move(recording);
    ++restructures_;
    return Ok(unit);
}

} // namespace vernon::program

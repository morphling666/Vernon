#include "program/core/program_recording.h"

#include <cstddef>
#include <cstring>
#include <utility>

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

} // namespace vernon::program

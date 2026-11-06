#include "program/core/program_recording.h"

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <map>
#include <utility>
#include <vector>

namespace vernon::program {
namespace {

std::string runtimeError(VernonRuntimeContext *runtime, const std::string &fallback) {
    const VernonStringView error = vernonRuntimeGetLastError(runtime);
    return error.data != nullptr && error.size != 0 ? std::string(error.data, error.size) : fallback;
}

Option<std::string> indexedDrawError(const ProgramIndexedDraw &draw) {
    if (draw.first_index_byte_offset % sizeof(u32) != 0) {
        return std::string("Program indexed draw starts inside an index");
    }
    if (draw.first_index_byte_offset > draw.index.byte_size ||
        draw.index.index_count > (draw.index.byte_size - draw.first_index_byte_offset) / sizeof(u32)) {
        return std::string("Program indexed draw reads past its index range");
    }
    return none;
}

VernonRuntimeProviderDrawRecord drawRecord(const ProgramIndexedDraw &draw) {
    return {draw.index.index_count, draw.instance_count, static_cast<u32>(draw.first_index_byte_offset / sizeof(u32)),
            draw.base_vertex, draw.first_instance};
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
        // The native set copies host bytes, shapes and strides; device resources are retained here.
        if (vernonRuntimeBindingSetBind(sealed->set_, &binding->argument, nullptr) != VERNON_STATUS_OK) {
            const ProgramParameter *parameter = parameters_by_slot_[binding->argument.slot];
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

ProgramRecording::ProgramRecording(std::shared_ptr<ProgramExecutable> program, VernonRuntimeContext *runtime,
                                   const ProgramBindingSet *bindings, usize graphics_node, VernonProgramNodeId node)
    : program_(std::move(program)), runtime_(runtime), bindings_(bindings), graphics_node_(graphics_node), node_(node) {
}

Result<std::shared_ptr<ProgramRecording>, std::string> ProgramRecording::create(const ProgramBindingSet &bindings,
                                                                                usize graphics_node) {
    const VernonProgramGraphicsControlsView *controls = bindings.program_->graphicsControls(graphics_node);
    if (controls == nullptr) {
        return Err("Program graphics node index is out of range");
    }
    return Ok(std::shared_ptr<ProgramRecording>(
        new ProgramRecording(bindings.program_, bindings.runtime_, &bindings, graphics_node, controls->node)));
}

Result<Unit, std::string> ProgramRecording::record(ProgramGraphicsRecording recording) {
    commands_ = {};
    pass_table_.reset();
    telemetry_ = {};
    auto table = buildPassTable(recording);
    if (!table) {
        return Err(std::move(table).unwrap_err());
    }
    commands_ = std::move(recording);
    pass_table_ = std::move(table).unwrap();
    ++records_;
    telemetry_ = {1, 0, 0, 0};
    for (const ProgramGraphicsRecording::Command &command : commands_.commands_) {
        telemetry_.pipeline_binds += command.kind == VERNON_GRAPHICS_COMMAND_BIND_PIPELINE;
        telemetry_.set_binds += command.kind == VERNON_GRAPHICS_COMMAND_BIND_SET;
        if (command.kind == VERNON_GRAPHICS_COMMAND_DRAW) {
            telemetry_.draws +=
                (command.indexed_draw ? command.indexed_draw->instance_count : command.draw.instance_count) != 0;
        }
    }
    return Ok(unit);
}

Result<std::shared_ptr<ProgramPassTable>, std::string>
ProgramRecording::buildPassTable(const ProgramGraphicsRecording &recording) const {
    auto table = std::make_shared<ProgramPassTable>();
    const std::vector<ProgramGraphicsRecording::Command> &commands = recording.commands_;
    // Reserved, so that entries point into `indices` stably.
    table->indices.reserve(commands.size());
    table->record_of.assign(commands.size(), SIZE_MAX);
    std::shared_ptr<const ProgramGraphicsPipeline> pipeline;
    // Runtime keeps a bound set's entries across entries and pipeline switches, as a recording does.
    std::vector<const VernonBindingSet *> pending_sets;
    std::vector<VernonScheduleDebugCommand> pending_debug;
    usize debug_depth = 0;
    VernonDynamicState dynamic{};
    // The entry later indexed draws extend, until a command other than a draw intervenes.
    Option<usize> open;
    const ProgramIndexBinding *openRange = nullptr;
    const auto closeRun = [&] { open = none; };
    for (const ProgramGraphicsRecording::Command &command : commands) {
        switch (command.kind) {
        case VERNON_GRAPHICS_COMMAND_BIND_PIPELINE:
            if (command.pipeline != nullptr &&
                (command.pipeline->pass() != program_ || command.pipeline->node() != node_)) {
                return Err("Program graphics recording binds a pipeline prepared for another node");
            }
            pipeline = command.pipeline;
            table->retained.push_back(command.pipeline);
            closeRun();
            continue;
        case VERNON_GRAPHICS_COMMAND_BIND_SET: {
            if (command.set == nullptr) {
                return Err("Program graphics recording binds a null binding set");
            }
            pending_sets.push_back(command.set->native());
            table->retained.push_back(command.set);
            closeRun();
            continue;
        }
        case VERNON_GRAPHICS_COMMAND_SET_VIEWPORT:
            dynamic.struct_size = sizeof(dynamic);
            std::copy(command.rect.begin(), command.rect.end(), dynamic.viewport);
            closeRun();
            continue;
        case VERNON_GRAPHICS_COMMAND_SET_SCISSOR:
            dynamic.struct_size = sizeof(dynamic);
            std::copy(command.rect.begin(), command.rect.end(), dynamic.scissor);
            closeRun();
            continue;
        case VERNON_GRAPHICS_COMMAND_SET_STENCIL_REFERENCE:
            dynamic.struct_size = sizeof(dynamic);
            dynamic.stencil_reference = command.stencil_reference;
            closeRun();
            continue;
        case VERNON_GRAPHICS_COMMAND_PUSH_DEBUG_GROUP:
        case VERNON_GRAPHICS_COMMAND_POP_DEBUG_GROUP:
        case VERNON_GRAPHICS_COMMAND_INSERT_DEBUG_MARKER: {
            if (command.kind == VERNON_GRAPHICS_COMMAND_PUSH_DEBUG_GROUP) {
                ++debug_depth;
            } else if (command.kind == VERNON_GRAPHICS_COMMAND_POP_DEBUG_GROUP && debug_depth-- == 0) {
                return Err("Program graphics recording pops a debug group it did not push");
            }
            const std::string &label = table->labels.emplace_back(command.label);
            pending_debug.push_back({static_cast<u32>(command.kind), {label.data(), label.size()}});
            closeRun();
            continue;
        }
        case VERNON_GRAPHICS_COMMAND_DRAW:
            break;
        }
        const ProgramIndexedDraw *indexed = command.indexed_draw ? &*command.indexed_draw : nullptr;
        if (indexed != nullptr) {
            if (Option<std::string> invalid = indexedDrawError(*indexed)) {
                return Err(std::move(*invalid));
            }
        }
        const auto record = [&] {
            table->record_of[static_cast<usize>(&command - commands.data())] = table->records.size();
            table->records.push_back(drawRecord(*indexed));
            ++table->counts[*open];
        };
        if (indexed != nullptr && open && sameIndexRange(indexed->index, *openRange)) {
            record();
            continue;
        }
        VernonSchedulePassEntry entry{};
        entry.struct_size = sizeof(entry);
        entry.pipeline = pipeline != nullptr ? pipeline->native() : nullptr;
        entry.draw.struct_size = sizeof(entry.draw);
        entry.dynamic = dynamic;
        table->sets.push_back(std::move(pending_sets));
        pending_sets.clear();
        table->debug.push_back(std::move(pending_debug));
        pending_debug.clear();
        if (indexed == nullptr) {
            entry.draw.vertex_count = command.draw.vertex_count;
            entry.draw.instance_count = command.draw.instance_count;
            entry.draw.first_instance = command.draw.first_instance;
            table->entries.push_back(entry);
            table->counts.push_back(0);
            closeRun();
            continue;
        }
        VernonIndexBinding &index = table->indices.emplace_back();
        index.type = VERNON_INDEX_U32;
        index.index_count = static_cast<u32>(indexed->index.byte_size / sizeof(u32));
        auto index_reference = binding_detail::referenceBuffer(runtime_, indexed->index.buffer,
                                                               indexed->index.byte_offset, indexed->index.byte_size);
        if (!index_reference) {
            return Err(std::move(index_reference).unwrap_err());
        }
        index.resource = index_reference.unwrap();
        if (indexed->index.retained_resource != nullptr) {
            table->retained.push_back(indexed->index.retained_resource);
        }
        entry.draw.index_binding = &index;
        entry.stream.struct_size = sizeof(entry.stream);
        entry.stream.first_record = static_cast<u32>(table->records.size());
        entry.stream.count_index = static_cast<u32>(table->entries.size());
        table->entries.push_back(entry);
        table->counts.push_back(0);
        open = table->entries.size() - 1;
        openRange = &indexed->index;
        record();
    }
    if (debug_depth != 0) {
        return Err("Program graphics recording leaves a debug group open");
    }
    VernonRuntimeProviderResourceReference device_records{};
    if (recording.device_records_) {
        const ProgramBufferBinding &records = *recording.device_records_;
        if (records.byte_size < table->records.size() * sizeof(VernonRuntimeProviderDrawRecord)) {
            return Err("Program graphics recording streams more draws than its device records hold");
        }
        auto records_reference =
            binding_detail::referenceBuffer(runtime_, records.buffer, records.byte_offset, records.byte_size);
        if (!records_reference) {
            return Err(std::move(records_reference).unwrap_err());
        }
        device_records = records_reference.unwrap();
        if (records.retained_resource != nullptr) {
            table->retained.push_back(records.retained_resource);
        }
    }
    for (usize at = 0; at < table->entries.size(); ++at) {
        VernonSchedulePassEntry &entry = table->entries[at];
        entry.sets = table->sets[at].data();
        entry.set_count = table->sets[at].size();
        entry.debug_commands = table->debug[at].data();
        entry.debug_command_count = table->debug[at].size();
        if (entry.stream.struct_size != 0) {
            entry.stream.max_records = table->counts[at];
            if (recording.device_records_) {
                entry.stream.records = device_records;
            } else {
                entry.stream.host_records = table->records.data();
                entry.stream.host_counts = table->counts.data();
            }
        }
    }
    // `setDraw` changes only stream records under a revision, which no other table of the process has.
    static std::atomic<u64> revisions{0};
    table->table.struct_size = sizeof(table->table);
    table->table.entries = table->entries.data();
    table->table.entry_count = table->entries.size();
    table->table.revision = ++revisions;
    table->trailing_debug = std::move(pending_debug);
    table->table.debug_commands = table->trailing_debug.data();
    table->table.debug_command_count = table->trailing_debug.size();
    return Ok(std::move(table));
}

Result<Unit, std::string> ProgramRecording::setDraw(usize command, ProgramIndexedDraw draw) {
    std::vector<ProgramGraphicsRecording::Command> &commands = commands_.commands_;
    if (command >= commands.size() || commands[command].kind != VERNON_GRAPHICS_COMMAND_DRAW ||
        !commands[command].indexed_draw) {
        return Err("Program graphics command " + std::to_string(command) + " is not an indexed draw");
    }
    if (!sameIndexRange(draw.index, commands[command].indexed_draw->index)) {
        return Err("Program graphics draw " + std::to_string(command) + " cannot change its index binding");
    }
    if (Option<std::string> invalid = indexedDrawError(draw)) {
        return Err(std::move(*invalid));
    }
    VernonRuntimeProviderDrawRecord &record = pass_table_->records[pass_table_->record_of[command]];
    telemetry_.draws += static_cast<u64>(draw.instance_count != 0) - static_cast<u64>(record.instance_count != 0);
    record = drawRecord(draw);
    commands[command].indexed_draw = std::move(draw);
    return Ok(unit);
}

Result<Unit, std::string> ProgramRecording::setInstanceCounts(const VernonRuntimeProviderDrawRecord *records,
                                                              usize count) {
    if (pass_table_ == nullptr || count != pass_table_->records.size()) {
        return Err("Program graphics recording takes one instance count per indexed draw");
    }
    u64 draws = telemetry_.draws;
    for (usize at = 0; at < count; ++at) {
        u32 &instances = pass_table_->records[at].instance_count;
        draws += static_cast<u64>(records[at].instance_count != 0) - static_cast<u64>(instances != 0);
        instances = records[at].instance_count;
    }
    telemetry_.draws = draws;
    return Ok(unit);
}

} // namespace vernon::program

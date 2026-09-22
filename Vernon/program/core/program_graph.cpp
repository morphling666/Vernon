#include "program/core/program_graph.h"

#include <type_traits>
#include <utility>

namespace vernon::program {
namespace {

std::string runtimeError(VernonRuntimeContext *runtime, const std::string &fallback) {
    const VernonStringView error = vernonRuntimeGetLastError(runtime);
    return error.data != nullptr && error.size != 0 ? std::string(error.data, error.size) : fallback;
}

VernonStringView stringView(const std::string &value) { return {value.data(), value.size()}; }

} // namespace

ProgramGraphState::ProgramGraphState(SharedProgramRuntime runtime_value, VernonProgramGraph *handle_value)
    : runtime(std::move(runtime_value)), handle(handle_value) {}

ProgramGraphState::~ProgramGraphState() { vernonRuntimeProgramGraphDestroy(handle); }

ProgramNodeBinding::ProgramNodeBinding(std::shared_ptr<ProgramGraphState> owner, VernonProgramNodeBindingToken token)
    : owner_(std::move(owner)), token_(token) {}

ProgramNode::ProgramNode(std::shared_ptr<ProgramGraphState> owner, VernonProgramNodeId id)
    : owner_(std::move(owner)), id_(id) {}

Result<ProgramNodeBinding, std::string> ProgramNode::boundary(VernonProgramBoundaryRole role,
                                                              const std::string &name) const {
    if (owner_ == nullptr || owner_->handle == nullptr) {
        return Err("Program node is not valid");
    }
    VernonProgramNodeBindingToken token{};
    token.struct_size = sizeof(token);
    if (vernonRuntimeProgramGraphFindBoundary(owner_->handle, id_, role, stringView(name), &token) !=
        VERNON_STATUS_OK) {
        return Err(runtimeError(owner_->runtime->context(), "Failed to find Program node boundary: " + name));
    }
    return Ok(ProgramNodeBinding(owner_, token));
}

ProgramGraphValue::ProgramGraphValue(std::shared_ptr<ProgramGraphState> owner, VernonProgramGraphValue value)
    : owner_(std::move(owner)), value_(value) {}

ProgramGraphStorage::ProgramGraphStorage(std::shared_ptr<ProgramGraphState> owner, VernonProgramGraphStorage storage)
    : owner_(std::move(owner)), storage_(storage) {}

ProgramGraph::ProgramGraph(std::shared_ptr<ProgramGraphState> state) : state_(std::move(state)) {}

Result<ProgramGraph, std::string> ProgramGraph::create(const ProgramAsset &context_asset) {
    VernonProgramGraph *graph = nullptr;
    if (vernonRuntimeProgramGraphCreateResult(context_asset.runtime_->context(), &graph) !=
        VERNON_RUNTIME_OPERATION_OK) {
        return Err(runtimeError(context_asset.runtime_->context(), "Failed to create Program graph"));
    }
    return Ok(ProgramGraph(std::make_shared<ProgramGraphState>(context_asset.runtime_, graph)));
}

Result<Unit, std::string> ProgramGraph::validateOwner(const std::shared_ptr<ProgramGraphState> &owner) const {
    if (owner == nullptr || owner != state_) {
        return Err("Program graph object belongs to another graph");
    }
    return Ok(unit);
}

Result<ProgramNode, std::string> ProgramGraph::add(const ProgramAsset &asset) { return add(asset, nullptr); }

Result<ProgramNode, std::string> ProgramGraph::add(const ProgramAsset &asset, const ProgramVariant &variant) {
    std::vector<VernonProgramSpecialization> values;
    values.reserve(variant.entries_.size());
    for (const ProgramVariant::Entry &entry : variant.entries_) {
        VernonProgramSpecialization specialization{};
        specialization.struct_size = sizeof(specialization);
        specialization.name = stringView(entry.name);
        specialization.kind = entry.kind;
        std::visit(
            [&](const auto &value) {
                using T = std::decay_t<decltype(value)>;
                if constexpr (std::is_same_v<T, bool>) {
                    specialization.value.boolean_value = value ? 1 : 0;
                } else if constexpr (std::is_same_v<T, i32>) {
                    specialization.value.i32_value = value;
                } else if constexpr (std::is_same_v<T, u32>) {
                    specialization.value.u32_value = value;
                } else if constexpr (std::is_same_v<T, f32>) {
                    specialization.value.f32_value = value;
                } else {
                    specialization.value.f64_value = value;
                }
            },
            entry.value);
        values.push_back(specialization);
    }
    VernonProgramVariantSelector selector{};
    selector.struct_size = sizeof(selector);
    selector.specializations = values.data();
    selector.specialization_count = values.size();
    return add(asset, &selector);
}

Result<ProgramNode, std::string> ProgramGraph::add(const ProgramAsset &asset,
                                                   const VernonProgramVariantSelector *selector) {
    if (asset.runtime_ != state_->runtime) {
        return Err("Program graph nodes must use the same runtime context");
    }
    auto node_program = asset.resolve(selector);
    if (!node_program) {
        return Err(std::move(node_program).unwrap_err());
    }
    VernonProgramNodeId node{};
    if (vernonRuntimeProgramGraphAddProgram(state_->handle, asset.bundle_, selector, &node) != VERNON_STATUS_OK) {
        return Err(runtimeError(state_->runtime->context(), "Failed to add Program graph node"));
    }
    state_->nodes.push_back(node);
    state_->node_programs.emplace(node, std::move(node_program).unwrap());
    return Ok(ProgramNode(state_, node));
}

Result<ProgramGraphValue, std::string> ProgramGraph::createValue(const ProgramNodeBinding &source) {
    auto valid = validateOwner(source.owner_);
    if (!valid) {
        return Err(std::move(valid).unwrap_err());
    }
    VernonProgramGraphValue value{};
    value.struct_size = sizeof(value);
    if (vernonRuntimeProgramGraphCreateValue(state_->handle, &source.token_, &value) != VERNON_STATUS_OK) {
        return Err(runtimeError(state_->runtime->context(), "Failed to create Program graph value"));
    }
    return Ok(ProgramGraphValue(state_, value));
}

Result<Unit, std::string> ProgramGraph::connect(const ProgramGraphValue &value, const ProgramNodeBinding &destination) {
    auto value_valid = validateOwner(value.owner_);
    auto destination_valid = validateOwner(destination.owner_);
    if (!value_valid || !destination_valid) {
        return Err(!value_valid ? std::move(value_valid).unwrap_err() : std::move(destination_valid).unwrap_err());
    }
    if (vernonRuntimeProgramGraphConnectValue(state_->handle, &value.value_, &destination.token_) != VERNON_STATUS_OK) {
        return Err(runtimeError(state_->runtime->context(), "Failed to connect Program graph value"));
    }
    return Ok(unit);
}

Result<ProgramGraphStorage, std::string> ProgramGraph::createStorage(const ProgramNodeBinding &first_version) {
    auto valid = validateOwner(first_version.owner_);
    if (!valid) {
        return Err(std::move(valid).unwrap_err());
    }
    VernonProgramGraphStorage storage{};
    storage.struct_size = sizeof(storage);
    if (vernonRuntimeProgramGraphCreateStorage(state_->handle, &first_version.token_, &storage) != VERNON_STATUS_OK) {
        return Err(runtimeError(state_->runtime->context(), "Failed to create Program graph storage"));
    }
    return Ok(ProgramGraphStorage(state_, storage));
}

Result<Unit, std::string> ProgramGraph::append(const ProgramGraphStorage &storage,
                                               const ProgramNodeBinding &next_version) {
    auto storage_valid = validateOwner(storage.owner_);
    auto version_valid = validateOwner(next_version.owner_);
    if (!storage_valid || !version_valid) {
        return Err(!storage_valid ? std::move(storage_valid).unwrap_err() : std::move(version_valid).unwrap_err());
    }
    if (vernonRuntimeProgramGraphAppendStorage(state_->handle, &storage.storage_, &next_version.token_) !=
        VERNON_STATUS_OK) {
        return Err(runtimeError(state_->runtime->context(), "Failed to append Program graph storage"));
    }
    return Ok(unit);
}

Result<Unit, std::string> ProgramGraph::exportBoundary(const ProgramNodeBinding &boundary, const std::string &name) {
    auto valid = validateOwner(boundary.owner_);
    if (!valid) {
        return valid;
    }
    if (vernonRuntimeProgramGraphExportBoundary(state_->handle, &boundary.token_, stringView(name)) !=
        VERNON_STATUS_OK) {
        return Err(runtimeError(state_->runtime->context(), "Failed to export Program graph boundary: " + name));
    }
    return Ok(unit);
}

Result<Unit, std::string> ProgramGraph::exportValue(const ProgramGraphValue &value, const std::string &name) {
    auto valid = validateOwner(value.owner_);
    if (!valid) {
        return valid;
    }
    if (vernonRuntimeProgramGraphExportValue(state_->handle, &value.value_, stringView(name)) != VERNON_STATUS_OK) {
        return Err(runtimeError(state_->runtime->context(), "Failed to export Program graph value: " + name));
    }
    return Ok(unit);
}

Result<Unit, std::string> ProgramGraph::exportStorage(const ProgramGraphStorage &storage, const std::string &name) {
    auto valid = validateOwner(storage.owner_);
    if (!valid) {
        return valid;
    }
    if (vernonRuntimeProgramGraphExportStorage(state_->handle, &storage.storage_, stringView(name)) !=
        VERNON_STATUS_OK) {
        return Err(runtimeError(state_->runtime->context(), "Failed to export Program graph storage: " + name));
    }
    return Ok(unit);
}

Result<std::shared_ptr<ProgramExecutable>, std::string> ProgramGraph::resolve() {
    VernonProgramExecutable *executable = nullptr;
    if (vernonRuntimeResolveProgramGraphResult(state_->handle, &executable) != VERNON_RUNTIME_OPERATION_OK) {
        return Err(runtimeError(state_->runtime->context(), "Failed to resolve Program graph"));
    }
    return ProgramExecutable::create(state_->runtime, executable, state_);
}

} // namespace vernon::program

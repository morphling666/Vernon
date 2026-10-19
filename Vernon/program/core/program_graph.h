#ifndef VERNON_PROGRAM_GRAPH_H
#define VERNON_PROGRAM_GRAPH_H

#include "program/core/program_asset.h"

#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace vernon::program {

struct ProgramGraphState {
    ProgramGraphState(SharedProgramRuntime runtime, VernonProgramGraph *handle);
    ~ProgramGraphState();

    SharedProgramRuntime runtime;
    VernonProgramGraph *handle{};
    std::vector<VernonProgramNodeId> nodes;
    std::unordered_map<VernonProgramNodeId, std::shared_ptr<ProgramExecutable>> node_programs;
};

class ProgramNodeBinding {
private:
    friend class ProgramGraph;
    friend class ProgramNode;
    ProgramNodeBinding(std::shared_ptr<ProgramGraphState> owner, VernonProgramNodeBindingToken token);

    std::shared_ptr<ProgramGraphState> owner_;
    VernonProgramNodeBindingToken token_{};
};

class ProgramNode {
public:
    ProgramNode(const ProgramNode &) = default;
    ProgramNode &operator=(const ProgramNode &) = default;
    ProgramNode(ProgramNode &&) noexcept = default;
    ProgramNode &operator=(ProgramNode &&) noexcept = default;

    u32 id() const { return id_; }
    Result<ProgramNodeBinding, std::string> boundary(VernonProgramBoundaryRole role, const std::string &name) const;

private:
    friend class ProgramGraph;
    friend class ProgramInvocation;
    friend class ProgramInvocationResult;
    ProgramNode(std::shared_ptr<ProgramGraphState> owner, VernonProgramNodeId id);

    std::shared_ptr<ProgramGraphState> owner_;
    VernonProgramNodeId id_{};
};

class ProgramGraphValue {
private:
    friend class ProgramGraph;
    ProgramGraphValue(std::shared_ptr<ProgramGraphState> owner, VernonProgramGraphValue value);

    std::shared_ptr<ProgramGraphState> owner_;
    VernonProgramGraphValue value_{};
};

class ProgramGraphStorage {
private:
    friend class ProgramGraph;
    ProgramGraphStorage(std::shared_ptr<ProgramGraphState> owner, VernonProgramGraphStorage storage);

    std::shared_ptr<ProgramGraphState> owner_;
    VernonProgramGraphStorage storage_{};
};

class ProgramGraph {
public:
    static Result<ProgramGraph, std::string> create(const ProgramAsset &context_asset);

    ProgramGraph(const ProgramGraph &) = delete;
    ProgramGraph &operator=(const ProgramGraph &) = delete;
    ProgramGraph(ProgramGraph &&) noexcept = default;
    ProgramGraph &operator=(ProgramGraph &&) noexcept = default;

    /// `label` names the node in debug groups and diagnostics; empty names it after the asset id.
    Result<ProgramNode, std::string> add(const ProgramAsset &asset, std::string_view label = {});
    Result<ProgramNode, std::string> add(const ProgramAsset &asset, const ProgramVariant &variant,
                                         std::string_view label = {});
    Result<ProgramGraphValue, std::string> createValue(const ProgramNodeBinding &source);
    Result<Unit, std::string> connect(const ProgramGraphValue &value, const ProgramNodeBinding &destination);
    Result<ProgramGraphStorage, std::string> createStorage(const ProgramNodeBinding &first_version);
    Result<Unit, std::string> append(const ProgramGraphStorage &storage, const ProgramNodeBinding &next_version);
    Result<Unit, std::string> exportBoundary(const ProgramNodeBinding &boundary, const std::string &name);
    Result<Unit, std::string> exportValue(const ProgramGraphValue &value, const std::string &name);
    Result<Unit, std::string> exportStorage(const ProgramGraphStorage &storage, const std::string &name);
    Result<std::shared_ptr<ProgramExecutable>, std::string> resolve();

private:
    explicit ProgramGraph(std::shared_ptr<ProgramGraphState> state);
    Result<ProgramNode, std::string> add(const ProgramAsset &asset, const VernonProgramVariantSelector *selector,
                                         std::string_view label);
    Result<Unit, std::string> validateOwner(const std::shared_ptr<ProgramGraphState> &owner) const;

    std::shared_ptr<ProgramGraphState> state_;
};

} // namespace vernon::program

#endif

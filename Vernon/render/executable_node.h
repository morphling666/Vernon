#pragma once
#ifndef VERNON_EXECUTABLE_NODE_H
#define VERNON_EXECUTABLE_NODE_H

#include "program/core/program_binding.h"
#include "program/core/program_graph.h"
#include "program/core/program_invocation.h"
#include "utils/module.h"
#include "utils/types.h"

#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace vernon {

class Scene;
class Camera;

namespace render {

/// Per-frame context passed to ExecutableNode::execute().
struct FrameContext {
    Scene *scene{nullptr};
    Camera *camera{nullptr};
};

/// Compat alias: existing passes still take RenderContext *.
using RenderContext = FrameContext;

/// One schedulable unit on ExecutionGraph. Entry is execute(), not render().
/// Draw vs dispatch vs pullback is decided by the Program / work the node runs,
/// not by a kind tag on this type.
class ExecutableNode : public utils::Module {
public:
    template <typename... InputT>
    ExecutableNode(std::string name, const InputT &...inputs) : utils::Module(inputs...), name_(std::move(name)) {
        before = []() {};
        after = []() {};
    }

    const std::string &name() const { return name_; }

    virtual void execute();
    virtual ~ExecutableNode() = default;

    /// Optional hooks around execute() (ExecutionGraph calls these).
    std::function<void()> before;
    std::function<void()> after;

protected:
    std::string name_;
};

/// Program-backed node: holds ProgramExecutable + BindingSet; execute() builds
/// ProgramInvocation and invoke()s. Subclasses typically override execute() to
/// set color/depth targets or compute grid before invoking.
class ProgramExecutableNode : public ExecutableNode {
public:
    ProgramExecutableNode(std::string name, std::shared_ptr<program::ProgramExecutable> program);

    /// Same ProgramExecutable, with an optional ProgramGraph node for pullback wiring.
    ProgramExecutableNode(std::string name, program::ProgramNode node,
                          std::shared_ptr<program::ProgramExecutable> program);

    program::ProgramBindingSet &bindings();
    const program::ProgramBindingSet &bindings() const;
    const std::shared_ptr<program::ProgramExecutable> &program() const { return program_; }
    const std::optional<program::ProgramNode> &programNode() const { return program_node_; }

    /// Default: empty invocation (no targets/grid) then invoke. Override for real draws.
    void execute() override;

protected:
    Result<Unit, std::string> ensureBindings();
    program::ProgramInvocation makeInvocation() const;
    Result<program::ProgramInvocationResult, std::string>
    invokePrepared(program::ProgramInvocation &invocation, const program::ProgramInvocationOptions &options = {}) const;

    std::shared_ptr<program::ProgramExecutable> program_;
    std::unique_ptr<program::ProgramBindingSet> bindings_;
    std::optional<program::ProgramNode> program_node_;
};

/// Runs an Engine Module callback (domain update / subgraph tick).
class ModuleExecutableNode : public ExecutableNode {
public:
    ModuleExecutableNode(std::string name, std::function<void()> work);

    void execute() override;

private:
    std::function<void()> work_;
};

} // namespace render
} // namespace vernon

#endif

#include "executable_node.h"

#include "logger/logger.h"

namespace vernon::render {

void ExecutableNode::execute() {}

ProgramExecutableNode::ProgramExecutableNode(std::string name, std::shared_ptr<program::ProgramExecutable> program)
    : ExecutableNode(std::move(name)), program_(std::move(program)) {
    if (program_ == nullptr) {
        VERNON_PANIC("ProgramExecutableNode requires a non-null ProgramExecutable");
    }
    bindings_ = std::make_unique<program::ProgramBindingSet>(program_);
}

ProgramExecutableNode::ProgramExecutableNode(std::string name, program::ProgramNode node,
                                             std::shared_ptr<program::ProgramExecutable> program)
    : ProgramExecutableNode(std::move(name), std::move(program)) {
    program_node_ = std::move(node);
}

program::ProgramBindingSet &ProgramExecutableNode::bindings() {
    if (bindings_ == nullptr) {
        VERNON_PANIC("ProgramExecutableNode bindings are not initialized");
    }
    return *bindings_;
}

const program::ProgramBindingSet &ProgramExecutableNode::bindings() const {
    if (bindings_ == nullptr) {
        VERNON_PANIC("ProgramExecutableNode bindings are not initialized");
    }
    return *bindings_;
}

Result<Unit, std::string> ProgramExecutableNode::ensureBindings() {
    if (program_ == nullptr) {
        return Err(std::string("ProgramExecutableNode has no ProgramExecutable"));
    }
    if (bindings_ == nullptr) {
        bindings_ = std::make_unique<program::ProgramBindingSet>(program_);
    }
    return Ok(unit);
}

program::ProgramInvocation ProgramExecutableNode::makeInvocation() const {
    return program::ProgramInvocation(bindings());
}

Result<program::ProgramInvocationResult, std::string>
ProgramExecutableNode::invokePrepared(program::ProgramInvocation &invocation,
                                      const program::ProgramInvocationOptions &options) const {
    return invocation.invoke(options);
}

void ProgramExecutableNode::execute() {
    auto ready = ensureBindings();
    if (!ready) {
        VERNON_PANIC("ProgramExecutableNode::execute failed: {}", ready.unwrap_err());
    }
    program::ProgramInvocation invocation = makeInvocation();
    auto invoked = invokePrepared(invocation);
    if (!invoked) {
        VERNON_PANIC("ProgramExecutableNode::execute invoke failed: {}", invoked.unwrap_err());
    }
}

ModuleExecutableNode::ModuleExecutableNode(std::string name, std::function<void()> work)
    : ExecutableNode(std::move(name)), work_(std::move(work)) {}

void ModuleExecutableNode::execute() {
    if (work_) {
        work_();
    }
}

} // namespace vernon::render

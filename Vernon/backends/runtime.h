#ifndef VERNON_BACKENDS_RUNTIME_H
#define VERNON_BACKENDS_RUNTIME_H

#include "backends/backend.h"
#include "backends/immediate.h"
#include "program/core/program_runtime.h"

#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace vernon::backend {

/// Process-local Engine Runtime over VernonRHI: shared by graphics and compute
/// Program paths. Owns the RHI device, Program runtime context, and optional
/// ImmediateTargets. Does not own render texture storages.
class Runtime {
public:
    using Hook = std::function<void()>;

    static Result<Unit, std::string> initialize(DeviceBackend backend);
    static void flush();
    static void shutdown();
    static bool initialized();

    /// Runs at the start of shutdown(), before the RHI device is destroyed.
    static void addPreShutdownHook(Hook hook);
    /// Runs on each flush() while the Runtime is initialized (e.g. deferred
    /// texture deletes owned by render).
    static void addFrameEndHook(Hook hook);

    static VernonRhiDevice rhiDevice();
    static ImmediateTargets &immediate();
    static VernonRuntimeContext &programRuntime();
    static program::SharedProgramRuntime programRuntimeState();

private:
    Runtime() = default;
    static Runtime &instance();
    void assertOwnerThread() const;
    static void makeProgramContextCurrent(void *user_data);
    static void *programOpenGLProcAddress(void *user_data, const char *name);

    std::thread::id owner_thread_;
    VernonRhiDevice rhi_device_{static_cast<u32>(VERNON_RHI_INVALID_HANDLE_INDEX), 0};
    std::unique_ptr<ImmediateTargets> immediate_;
    program::SharedProgramRuntime program_runtime_;
    void *program_window_{nullptr};
    void *program_gl_context_{nullptr};
};

} // namespace vernon::backend

#endif

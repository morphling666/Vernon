#ifndef VERNON_BACKENDS_RUNTIME_H
#define VERNON_BACKENDS_RUNTIME_H

#include "backends/backend.h"
#include "program/core/program_runtime.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace vernon::backend {

/// Process-local Engine Runtime over VernonHal: shared by graphics and compute
/// Program paths. Owns the HAL device, whose runtime context Programs run on.
/// Does not own render texture storages.
class Runtime {
public:
    using Hook = std::function<void()>;

    static Result<Unit, std::string> initialize(DeviceBackend backend);
    static void flush();
    static void shutdown();
    static bool initialized();

    /// Runs at the start of shutdown(), before the HAL device is destroyed.
    static void addPreShutdownHook(Hook hook);
    /// Runs on each flush() while the Runtime is initialized (e.g. deferred
    /// texture deletes owned by render).
    static void addFrameEndHook(Hook hook);

    static VernonHalDevice *halDevice();
    static VernonRuntimeContext &programRuntime();
    static program::SharedProgramRuntime programRuntimeState();

private:
    Runtime() = default;
    static Runtime &instance();
    static Result<Unit, std::string> initializeOpenGL();
    /// Vulkan, DirectX 12 and Metal devices own their native device, so they need no host context.
    static Result<Unit, std::string> initializeOwned(VernonRuntimeBackend backend, const char *what);
    void assertOwnerThread() const;
    static void makeProgramContextCurrent(void *user_data);
    static void *programOpenGLProcAddress(void *user_data, const char *name);

    std::thread::id owner_thread_;
    program::SharedProgramRuntime program_runtime_;
};

} // namespace vernon::backend

#endif

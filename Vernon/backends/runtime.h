#ifndef VERNON_BACKENDS_RUNTIME_H
#define VERNON_BACKENDS_RUNTIME_H

#include "backends/backend.h"
#include "backends/device_runtime.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

struct SDL_Window;
struct SDL_GLContextState;

namespace vernon::backend {

/// Whether Programs cooked for `target` run on a graphics device.
bool isGraphicsTarget(VernonRuntimeBackend target);

/// The process's devices over VernonHal, each with the runtime context its Programs run on: the host CPU and the CUDA
/// device, which exist for the whole process from their first use, and at most one graphics device, which
/// `initialize` creates and `shutdown` destroys. Windows present on the graphics device; they create none. Does not
/// own render texture storages.
///
/// VernonBackendRuntime defines the devices Programs reach; `initialize`, `flush`, `shutdown`, the hooks and
/// `openGLContext` are VernonBackendGraphics's, which alone links SDL and the GL loader.
class Runtime {
public:
    using Hook = std::function<void()>;

    /// Creates the graphics device `preference` names. An OpenGL or OpenGL ES device lives on a context of a hidden
    /// window the Runtime owns, which windows make current to present.
    static Result<Unit, std::string> initialize(const DevicePreference &preference);
    static void flush();
    static void shutdown();
    /// Whether the graphics device exists.
    static bool initialized();

    /// Runs at the start of shutdown(), before the HAL device is destroyed.
    static void addPreShutdownHook(Hook hook);
    /// Runs on each flush() while the Runtime is initialized (e.g. deferred
    /// texture deletes owned by render).
    static void addFrameEndHook(Hook hook);

    /// The graphics device's.
    static VernonHalDevice *halDevice();
    static VernonRuntimeContext &programRuntime();
    static SharedDeviceRuntime graphicsDeviceRuntime();
    static DeviceBackend graphicsBackend();
    /// The context an OpenGL graphics device lives on; null for any other device.
    static SDL_GLContextState *openGLContext();

    /// The device Programs cooked for `target` run on: the CPU's, created on first use; the CUDA device's, created on
    /// first use where the build and the machine have one; or the graphics device's, which none is for a target of
    /// another graphics API, since that is another device's copy of a Program. Fails for a graphics target while no
    /// graphics device exists, and for a CUDA target without CUDA.
    static Result<SharedDeviceRuntime, std::string> deviceRuntimeFor(VernonRuntimeBackend target);

private:
    Runtime() = default;
    static Runtime &instance();
    /// Adds the preference's validation and label flags to `descriptor`'s.
    static Result<VernonHalDevice *, std::string> createDevice(VernonHalDeviceDescriptor descriptor,
                                                               const DevicePreference &preference, const char *what);
    static Result<Unit, std::string> initializeOpenGL(VernonRuntimeBackend target, const DevicePreference &preference);
    /// Vulkan, DirectX 12 and Metal devices own their native device, so they need no host context.
    static Result<Unit, std::string> initializeOwned(VernonRuntimeBackend backend, const DevicePreference &preference,
                                                     const char *what);
    void assertOwnerThread() const;
    static void makeProgramContextCurrent(void *user_data);
    static void *programOpenGLProcAddress(void *user_data, const char *name);

    std::thread::id owner_thread_;
    DeviceBackend graphics_backend_{};
    SharedDeviceRuntime graphics_runtime_;
    SDL_Window *gl_window_{};
    SDL_GLContextState *gl_context_{};
    std::mutex compute_mutex_;
    SharedDeviceRuntime cpu_runtime_;
    SharedDeviceRuntime cuda_runtime_;
};

/// The role a device's Programs run in: the host's for the CPU, the compute device's for CUDA, and the graphics
/// device's for every graphics API.
DeviceRole deviceRole(DeviceBackend backend);

} // namespace vernon::backend

#endif

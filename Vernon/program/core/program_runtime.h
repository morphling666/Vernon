#ifndef VERNON_PROGRAM_RUNTIME_H
#define VERNON_PROGRAM_RUNTIME_H

#include <VernonHal.h>
#include <VernonRuntime.h>

#include <memory>

namespace vernon::program {

/// A HAL device and the runtime context it owns, which Programs load and link on. Destroying the state destroys the
/// device, so every resource and schedule made on it is released first.
class ProgramRuntimeState {
public:
    ProgramRuntimeState(VernonHalDevice *device, VernonRuntimeBackend backend, void *window = nullptr,
                        void *graphics_context = nullptr);
    ProgramRuntimeState(const ProgramRuntimeState &) = delete;
    ProgramRuntimeState &operator=(const ProgramRuntimeState &) = delete;
    ~ProgramRuntimeState();

    VernonHalDevice *device() const { return device_; }
    VernonRuntimeContext *context() const { return vernonHalDeviceGetRuntime(device_); }
    VernonRuntimeBackend backend() const { return backend_; }
    void *window() const { return window_; }
    void *graphicsContext() const { return graphics_context_; }
    /// An OpenGL device is created after its state, which its context callbacks receive.
    void setDevice(VernonHalDevice *device) { device_ = device; }

private:
    VernonHalDevice *device_{};
    VernonRuntimeBackend backend_{};
    void *window_{};
    void *graphics_context_{};
};

using SharedProgramRuntime = std::shared_ptr<ProgramRuntimeState>;

} // namespace vernon::program

#endif

#ifndef VERNON_BACKENDS_DEVICE_RUNTIME_H
#define VERNON_BACKENDS_DEVICE_RUNTIME_H

#include <VernonHal.h>
#include <VernonRuntime.h>

#include <cstdint>
#include <memory>

namespace vernon::backend {

/// The device a Program runs on, each with its own copy of the Program under the same id: the host CPU, the graphics
/// device the windows render with, or the compute device (CUDA). The graphics device also runs CPU copies, as a frame
/// does the instance cull where its device has no compute shaders.
enum class DeviceRole : uint8_t { Host, Graphics, Compute };

/// A HAL device and the runtime context it owns, which Programs load and link on. Destroying the state destroys the
/// device, so every resource and schedule made on it is released first.
class DeviceRuntime {
public:
    DeviceRuntime(VernonHalDevice *device, VernonRuntimeBackend backend, void *window = nullptr,
                  void *graphics_context = nullptr);
    DeviceRuntime(const DeviceRuntime &) = delete;
    DeviceRuntime &operator=(const DeviceRuntime &) = delete;
    ~DeviceRuntime();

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

using SharedDeviceRuntime = std::shared_ptr<DeviceRuntime>;

} // namespace vernon::backend

#endif

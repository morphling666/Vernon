#include "backends/device_runtime.h"

#include <cassert>

namespace vernon::backend {

DeviceRuntime::DeviceRuntime(VernonHalDevice *device, VernonRuntimeBackend backend, void *window,
                             void *graphics_context)
    : device_(device), backend_(backend), window_(window), graphics_context_(graphics_context) {}

DeviceRuntime::~DeviceRuntime() {
    if (device_ == nullptr) {
        return;
    }
    const VernonHalStatus status = vernonHalDestroyDevice(device_);
    assert(status == VERNON_HAL_OK && "release every HAL object and schedule before the device");
    (void)status;
}

} // namespace vernon::backend

#ifndef VERNON_BACKENDS_BACKEND_H
#define VERNON_BACKENDS_BACKEND_H

#include "utils/option.hpp"
#include "utils/types.h"

namespace vernon::backend {

enum class DeviceBackend : u8 { DirectX, Vulkan, Cuda, Metal, OpenGL, OpenGLES, Cpu };

/// An API version, such as OpenGL 3.3.
struct ApiVersion {
    u32 major{};
    u32 minor{};

    friend bool operator<=(const ApiVersion &left, const ApiVersion &right) {
        return left.major < right.major || (left.major == right.major && left.minor <= right.minor);
    }
};

/// The device the process asks for. It must be set before the first window creates the device, as a test device row
/// or an application flag does.
struct DevicePreference {
    DeviceBackend backend{DeviceBackend::OpenGL};
    /// The newest API version the device may be created with; none takes the newest the driver offers.
    Option<ApiVersion> max_version;
    /// Checks native errors around every operation, attributing each to its operation; otherwise an error fails the
    /// next completed submission.
    bool validation{};
    /// Sends debug groups and markers to the native API, for capture tools.
    bool labels{};
    /// Lets the device collect driver errors through the GL context's debug output. A process that installs its own
    /// debug callback must clear it.
    bool owns_debug_output{true};
};

void setDevicePreference(const DevicePreference &preference);
const DevicePreference &devicePreference();

} // namespace vernon::backend

#endif

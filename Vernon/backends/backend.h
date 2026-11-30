#ifndef VERNON_BACKENDS_BACKEND_H
#define VERNON_BACKENDS_BACKEND_H

#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <string>
#include <string_view>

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

/// The device a process creates unless it asks for another: the build's VERNON_GRAPHICS_BACKEND.
inline constexpr DeviceBackend default_device_backend{DeviceBackend::VERNON_DEFAULT_DEVICE_BACKEND};

/// The device the process asks for. It must be set before the first window creates the device, as a test device row
/// or an application flag does.
struct DevicePreference {
    DeviceBackend backend{default_device_backend};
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

/// Points `preference` at the device `name`: cpu, cuda, opengl, opengl33 (OpenGL capped at 3.3), vulkan, directx or
/// metal. A device the build cooks no Programs for cannot be asked for.
Result<Unit, std::string> selectDevice(DevicePreference &preference, std::string_view name);

} // namespace vernon::backend

#endif

#ifndef VERNON_BACKENDS_RHI_ERROR_H
#define VERNON_BACKENDS_RHI_ERROR_H

#include <VernonRHI.h>

#include <string>
#include <string_view>

namespace vernon::backend {

/// The device's last error, or `fallback` when the device reported none.
inline std::string rhiLastError(VernonRhiDevice device, std::string_view fallback) {
    const VernonStringView error = vernonRhiDeviceGetLastError(device);
    return error.data != nullptr && error.size != 0 ? std::string(error.data, error.size) : std::string(fallback);
}

} // namespace vernon::backend

#endif

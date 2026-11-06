#ifndef VERNON_BACKENDS_HAL_ERROR_H
#define VERNON_BACKENDS_HAL_ERROR_H

#include <VernonHal.h>

#include <string>
#include <string_view>

namespace vernon::backend {

/// The calling thread's last HAL error, or `fallback` when the HAL reported none.
inline std::string halLastError(std::string_view fallback) {
    const VernonStringView error = vernonHalGetLastError();
    return error.data != nullptr && error.size != 0 ? std::string(error.data, error.size) : std::string(fallback);
}

} // namespace vernon::backend

#endif

#ifndef VERNON_PYTHON_ALLOWED_H
#define VERNON_PYTHON_ALLOWED_H

#include "utils/types.h"
#include "world/schedule.h"

#include <stdexcept>
#include <string>

namespace vernon {

/// Raises what a `world::check*` refuses: a hand-written binding asks before it touches a world a Python system may
/// be running on, as the generated API functions do.
inline void requireAllowed(Result<Unit, std::string> allowed) {
    if (!allowed) {
        throw std::runtime_error(std::move(allowed).unwrap_err());
    }
}

} // namespace vernon

#endif

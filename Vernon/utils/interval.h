#ifndef VERNON_UTILS_INTERVAL_H
#define VERNON_UTILS_INTERVAL_H

#include "utils/types.h"

#include <cmath>

namespace vernon {

/// The closed interval `[lower, upper]`.
struct Interval {
    f64 lower{0.0};
    f64 upper{0.0};

    bool finiteAndOrdered() const { return std::isfinite(lower) && std::isfinite(upper) && lower <= upper; }
};

} // namespace vernon

#endif

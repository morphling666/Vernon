#ifndef VERNON_API_TRANSFORM_ABI_H
#define VERNON_API_TRANSFORM_ABI_H

#include "api/generated/vernon_api.h"
#include "scene/transform_hierarchy.h"
#include "utils/result.hpp"

#include <string>

namespace vernon::api {

/// The fields of the transform's kind set, the others zero.
VernonEngineTransform toC(const SpaceTransform &value);
/// The transform of `value`'s kind from its fields; an unknown kind or fields no such transform has are an error.
Result<SpaceTransform, std::string> fromC(const VernonEngineTransform &value);

} // namespace vernon::api

#endif

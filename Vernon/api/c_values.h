#ifndef VERNON_API_C_VALUES_H
#define VERNON_API_C_VALUES_H

#include "api/generated/vernon_engine_api.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"
#include "vernon_host/bindgen.hpp"
#include "world/transform_hierarchy.h"

#include <Eigen/Core>

#include <string>
#include <string_view>
#include <utility>

namespace vernon::api {

Eigen::Vector3f fromC(const f32 (&value)[3]);
Eigen::Vector3d fromC(const f64 (&value)[3]);
/// Rows.
Eigen::Matrix3d fromC(const f64 (&value)[9]);
void toC(const Eigen::Vector3f &value, f32 (&out)[3]);
void toC(const Eigen::Vector3d &value, f64 (&out)[3]);
void toC(const Eigen::Matrix3d &value, f64 (&out)[9]);

/// The fields of the transform's kind set, the others zero.
VernonEngineTransform toC(const SpaceTransform &value);
/// The transform of `value`'s kind from its fields; an unknown kind or fields no such transform has are an error.
Result<SpaceTransform, std::string> fromC(const VernonEngineTransform &value);

/// The engine library's own descriptor of the schema Struct or enum `name`; null for another name.
const VhType *libraryType(std::string_view name);
/// The name of enum `type`'s member of `value`; none when no member has it.
Option<std::string_view> enumeratorName(const VhType &type, i64 value);
Option<i64> enumeratorValue(const VhType &type, std::string_view name);

/// An engine result as the generated thunks return it, its error failing the call.
template <typename T> vh::Result<T> toVh(Result<T, std::string> result) {
    if (!result) {
        return vh::fail(std::move(result).unwrap_err());
    }
    return std::move(result).unwrap();
}

inline vh::Status toVh(Result<Unit, std::string> result) {
    if (!result) {
        return vh::fail(std::move(result).unwrap_err());
    }
    return {};
}

} // namespace vernon::api

#endif

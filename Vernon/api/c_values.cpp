#include "api/c_values.h"

#include "utils/format.hpp"

#include <Eigen/Core>

namespace vernon::api {
namespace {

using Rotation = utils::Rotation<f64, 3>;
using RowMajor3d = Eigen::Matrix<f64, 3, 3, Eigen::RowMajor>;

template <typename Transform>
Result<SpaceTransform, std::string> checked(Result<Transform, utils::TransformError> made) {
    if (!made) {
        return Err(std::string(utils::describe(made.unwrap_err())));
    }
    return Ok(SpaceTransform(std::move(made).unwrap()));
}

Result<Rotation, std::string> rotation(const f64 (&value)[9]) {
    auto made = Rotation::from(fromC(value));
    if (!made) {
        return Err(std::string(utils::describe(made.unwrap_err())));
    }
    return Ok(std::move(made).unwrap());
}

} // namespace

const VhType *libraryType(std::string_view name) {
    u32 count = 0;
    const VhType *const *types = vernon_engine_v0_types(&count);
    for (u32 index = 0; index < count; ++index) {
        if (types[index]->name != nullptr && name == types[index]->name) {
            return types[index];
        }
    }
    return nullptr;
}

Option<std::string_view> enumeratorName(const VhType &type, i64 value) {
    for (u32 index = 0; index < type.enumerator_count; ++index) {
        if (type.enumerators[index].value == value) {
            return std::string_view(type.enumerators[index].name);
        }
    }
    return none;
}

Option<i64> enumeratorValue(const VhType &type, std::string_view name) {
    for (u32 index = 0; index < type.enumerator_count; ++index) {
        if (name == type.enumerators[index].name) {
            return type.enumerators[index].value;
        }
    }
    return none;
}

Eigen::Vector3f fromC(const f32 (&value)[3]) { return {value[0], value[1], value[2]}; }

Eigen::Vector3d fromC(const f64 (&value)[3]) { return {value[0], value[1], value[2]}; }

Eigen::Matrix3d fromC(const f64 (&value)[9]) { return Eigen::Map<const RowMajor3d>(value); }

void toC(const Eigen::Vector3f &value, f32 (&out)[3]) {
    for (int axis = 0; axis < 3; ++axis) {
        out[axis] = value[axis];
    }
}

void toC(const Eigen::Vector3d &value, f64 (&out)[3]) {
    for (int axis = 0; axis < 3; ++axis) {
        out[axis] = value[axis];
    }
}

void toC(const Eigen::Matrix3d &value, f64 (&out)[9]) {
    Eigen::Map<RowMajor3d> rows(out);
    rows = value;
}

VernonEngineTransform toC(const SpaceTransform &value) {
    VernonEngineTransform result{};
    std::visit(
        [&result](const auto &transform) {
            using Kind = std::decay_t<decltype(transform)>;
            toC(Eigen::Vector3d(transform.translation()), result.translation);
            if constexpr (std::is_same_v<Kind, utils::RigidTransform<f64, 3>>) {
                result.kind = VernonEngineTransformKind_rigid;
                toC(Eigen::Matrix3d(transform.rotation().matrix()), result.rotation);
            } else if constexpr (std::is_same_v<Kind, utils::SimilarityTransform<f64, 3>>) {
                result.kind = VernonEngineTransformKind_similarity;
                toC(Eigen::Matrix3d(transform.rotation().matrix()), result.rotation);
                result.uniform_scale = transform.scale();
            } else if constexpr (std::is_same_v<Kind, utils::VectorScaleTransform<f64, 3>>) {
                result.kind = VernonEngineTransformKind_vector_scale;
                toC(Eigen::Matrix3d(transform.rotation().matrix()), result.rotation);
                toC(Eigen::Vector3d(transform.scale()), result.scale);
            } else {
                result.kind = VernonEngineTransformKind_affine;
                toC(Eigen::Matrix3d(transform.linear()), result.linear);
            }
        },
        value);
    return result;
}

Result<SpaceTransform, std::string> fromC(const VernonEngineTransform &value) {
    const Eigen::Vector3d translation = fromC(value.translation);
    switch (value.kind) {
    case VernonEngineTransformKind_rigid:
        return rotation(value.rotation).and_then([&translation](Rotation turn) {
            return checked(utils::RigidTransform<f64, 3>::from(std::move(turn), translation));
        });
    case VernonEngineTransformKind_similarity:
        return rotation(value.rotation).and_then([&](Rotation turn) {
            return checked(utils::SimilarityTransform<f64, 3>::from(std::move(turn), value.uniform_scale, translation));
        });
    case VernonEngineTransformKind_vector_scale:
        return rotation(value.rotation).and_then([&](Rotation turn) {
            return checked(utils::VectorScaleTransform<f64, 3>::from(std::move(turn), fromC(value.scale), translation));
        });
    case VernonEngineTransformKind_affine:
        return checked(utils::AffineTransform<f64, 3>::from(fromC(value.linear), translation));
    default:
        break;
    }
    return Err(utils::format("{} is no transform kind", static_cast<i64>(value.kind)));
}

} // namespace vernon::api

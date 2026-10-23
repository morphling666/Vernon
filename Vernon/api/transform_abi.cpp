#include "api/transform_abi.h"

#include "api/api_runtime.h"

namespace vernon::api {
namespace {

using Rotation = utils::Rotation<f64, 3>;

template <typename Transform>
Result<SpaceTransform, std::string> checked(Result<Transform, utils::TransformError> made) {
    if (!made) {
        return Err(std::string(utils::describe(made.unwrap_err())));
    }
    return Ok(SpaceTransform(std::move(made).unwrap()));
}

Result<Rotation, std::string> rotation(const VernonEngineMat3d &value) {
    auto made = Rotation::from(fromC(value));
    if (!made) {
        return Err(std::string(utils::describe(made.unwrap_err())));
    }
    return Ok(std::move(made).unwrap());
}

} // namespace

VernonEngineTransform toC(const SpaceTransform &value) {
    VernonEngineTransform result{};
    std::visit(
        [&result](const auto &transform) {
            using Kind = std::decay_t<decltype(transform)>;
            result.translation = toC(Eigen::Vector3d(transform.translation()));
            if constexpr (std::is_same_v<Kind, utils::RigidTransform<f64, 3>>) {
                result.kind = VERNON_ENGINE_TRANSFORM_KIND_RIGID;
                result.rotation = toC(Eigen::Matrix3d(transform.rotation().matrix()));
            } else if constexpr (std::is_same_v<Kind, utils::SimilarityTransform<f64, 3>>) {
                result.kind = VERNON_ENGINE_TRANSFORM_KIND_SIMILARITY;
                result.rotation = toC(Eigen::Matrix3d(transform.rotation().matrix()));
                result.uniform_scale = transform.scale();
            } else if constexpr (std::is_same_v<Kind, utils::VectorScaleTransform<f64, 3>>) {
                result.kind = VERNON_ENGINE_TRANSFORM_KIND_VECTOR_SCALE;
                result.rotation = toC(Eigen::Matrix3d(transform.rotation().matrix()));
                result.scale = toC(Eigen::Vector3d(transform.scale()));
            } else {
                result.kind = VERNON_ENGINE_TRANSFORM_KIND_AFFINE;
                result.linear = toC(Eigen::Matrix3d(transform.linear()));
            }
        },
        value);
    return result;
}

Result<SpaceTransform, std::string> fromC(const VernonEngineTransform &value) {
    const Eigen::Vector3d translation = fromC(value.translation);
    switch (value.kind) {
    case VERNON_ENGINE_TRANSFORM_KIND_RIGID:
        return rotation(value.rotation).and_then([&translation](Rotation turn) {
            return checked(utils::RigidTransform<f64, 3>::from(std::move(turn), translation));
        });
    case VERNON_ENGINE_TRANSFORM_KIND_SIMILARITY:
        return rotation(value.rotation).and_then([&](Rotation turn) {
            return checked(utils::SimilarityTransform<f64, 3>::from(std::move(turn), value.uniform_scale, translation));
        });
    case VERNON_ENGINE_TRANSFORM_KIND_VECTOR_SCALE:
        return rotation(value.rotation).and_then([&](Rotation turn) {
            return checked(utils::VectorScaleTransform<f64, 3>::from(std::move(turn), fromC(value.scale), translation));
        });
    case VERNON_ENGINE_TRANSFORM_KIND_AFFINE:
        return checked(utils::AffineTransform<f64, 3>::from(fromC(value.linear), translation));
    }
    return Err(utils::format("{} is no transform kind", static_cast<i64>(value.kind)));
}

} // namespace vernon::api

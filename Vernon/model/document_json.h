#ifndef VERNON_MODEL_DOCUMENT_JSON_H
#define VERNON_MODEL_DOCUMENT_JSON_H

#include "asset/asset_document.h"
#include "physics/articulation.h"
#include "world/transform_hierarchy.h"

#include <nlohmann/json.hpp>

#include <array>
#include <cmath>
#include <filesystem>
#include <initializer_list>
#include <string>
#include <string_view>
#include <vector>

/// Readers and writers of the values Layer 2 model documents share (`*.prefab.json`, `*.skeleton.json`, ...). Readers
/// name what they read in errors with `what`.
namespace vernon::document {

using Json = nlohmann::json;
using OrderedJson = nlohmann::ordered_json;

Result<Unit, std::string> onlyKeys(const Json &json, std::initializer_list<std::string_view> keys,
                                   const std::string &what);
/// The entries of the optional array `json[key]`.
Result<std::vector<Json>, std::string> entries(const Json &json, std::string_view key);
Result<std::string, std::string> text(const Json &json, std::string_view key, const std::string &what);
Result<asset::AssetId, std::string> idAt(const Json &json, std::string_view key, const std::string &what);
Result<f64, std::string> number(const Json &json, std::string_view key, const std::string &what);
/// `json[key]` when present, else `fallback`.
Result<f64, std::string> numberOr(const Json &json, std::string_view key, f64 fallback, const std::string &what);
bool positiveCount(const Json &value);

template <int N>
Result<Eigen::Matrix<f64, N, 1>, std::string> numbers(const Json &json, std::string_view key, const std::string &what) {
    const auto found = json.find(key);
    const auto fail = [&] {
        return Err(what + " needs " + std::string(key) + " of " + std::to_string(N) + " numbers");
    };
    if (found == json.end() || !found->is_array() || found->size() != static_cast<usize>(N)) {
        return fail();
    }
    Eigen::Matrix<f64, N, 1> out;
    for (int k = 0; k < N; ++k) {
        const Json &value = (*found)[static_cast<usize>(k)];
        if (!value.is_number() || !std::isfinite(value.get<f64>())) {
            return fail();
        }
        out[k] = value.get<f64>();
    }
    return Ok(out);
}

template <usize N>
Result<std::array<u32, N>, std::string> counts(const Json &json, std::string_view key, const std::string &what) {
    const auto found = json.find(key);
    const auto fail = [&] {
        return Err(what + " needs " + std::string(key) + " of " + std::to_string(N) + " positive integers");
    };
    if (found == json.end() || !found->is_array() || found->size() != N) {
        return fail();
    }
    std::array<u32, N> out{};
    for (usize k = 0; k < N; ++k) {
        const Json &value = (*found)[k];
        if (!positiveCount(value)) {
            return fail();
        }
        out[k] = static_cast<u32>(value.get<i64>());
    }
    return Ok(out);
}

template <typename Vector> OrderedJson array(const Vector &values) {
    OrderedJson out = OrderedJson::array();
    for (Eigen::Index k = 0; k < values.size(); ++k) {
        out.push_back(values[k]);
    }
    return out;
}

/// `json["source"]`, the uri of a document's source binary with `extension`: relative and below the document, with no
/// root and no `.` or `..` part, so a document never reaches outside its folder.
Result<std::filesystem::path, std::string> sourceUri(const Json &json, std::string_view extension);

/// The keys of a transform a frame takes besides its others.
inline constexpr std::initializer_list<std::string_view> transform_keys = {"translation", "rotation", "scale",
                                                                           "linear"};

/// The optional `translation` and `rotation` (a quaternion `[w, x, y, z]`) of `json`, identity when absent.
Result<utils::RigidTransform<f64, 3>, std::string> parseRigid(const Json &json, const std::string &what);
/// `parseRigid`'s keys with `scale` (a positive number for a uniform scale, or three for one per axis, applied before
/// the rotation), or `linear` (a 3x3 matrix by rows) instead of `rotation` and `scale` for any other affine map.
Result<SpaceTransform, std::string> parseTransform(const Json &json, const std::string &what);
/// Adds the keys `parseTransform` reads `transform` back from to `json`, leaving out identity parts.
void writeTransform(OrderedJson &json, const SpaceTransform &transform);

/// `written`, a document regenerated from what `authored` was read into, with every number that differs from
/// `authored`'s at the same place only by conversion noise (relative 1e-9) taken from `authored`, so saving a document
/// changes only what was edited. Documents keep rotations as quaternions and the engine as matrices, and the
/// conversions are not exact in floating point, so a regenerated document's last digits wander, and differently on
/// each platform's math library; a tool that rewrites an existing document saves through this. Objects match by key and
/// arrays by index when their lengths agree; anything else is `written`'s.
OrderedJson keepAuthored(const Json &authored, OrderedJson written);
/// Whether `written` says what `authored` does: equal once `keepAuthored` takes back what conversion changed.
bool sameDocument(const Json &authored, const OrderedJson &written);

/// `[lower, upper]`, ordered and finite.
Result<physics::Interval, std::string> interval(const Json &json, std::string_view key, const std::string &what);
OrderedJson intervalJson(const physics::Interval &interval);
/// `{solref?, solimp?, impratio?}`, each defaulting to `physics::SoftConstraint`'s.
Result<physics::SoftConstraint, std::string> softConstraint(const Json &json, const std::string &what);
OrderedJson softConstraintJson(const physics::SoftConstraint &softness);

} // namespace vernon::document

#endif

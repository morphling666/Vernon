#include "model/document_json.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace vernon::document {

Result<Unit, std::string> onlyKeys(const Json &json, std::initializer_list<std::string_view> keys,
                                   const std::string &what) {
    if (!json.is_object()) {
        return Err(what + " must be an object");
    }
    for (const auto &[key, value] : json.items()) {
        if (std::find(keys.begin(), keys.end(), key) == keys.end()) {
            return Err(what + " has an unknown key '" + key + "'");
        }
    }
    return Ok(unit);
}

Result<std::vector<Json>, std::string> entries(const Json &json, std::string_view key) {
    const auto found = json.find(key);
    if (found == json.end()) {
        return Ok(std::vector<Json>{});
    }
    if (!found->is_array()) {
        return Err(std::string(key) + " must be an array");
    }
    return Ok(std::vector<Json>(found->begin(), found->end()));
}

Result<std::string, std::string> text(const Json &json, std::string_view key, const std::string &what) {
    const auto found = json.find(key);
    if (found == json.end() || !found->is_string() || found->get<std::string>().empty()) {
        return Err(what + " needs a " + std::string(key) + " that is a nonempty string");
    }
    return Ok(found->get<std::string>());
}

Result<asset::AssetId, std::string> idAt(const Json &json, std::string_view key, const std::string &what) {
    auto parsed = asset::parseAssetId(json, key);
    if (!parsed) {
        return Err(what + ": " + parsed.unwrap_err());
    }
    return parsed;
}

Result<f64, std::string> number(const Json &json, std::string_view key, const std::string &what) {
    const auto found = json.find(key);
    if (found == json.end() || !found->is_number() || !std::isfinite(found->get<f64>())) {
        return Err(what + " needs a finite number " + std::string(key));
    }
    return Ok(found->get<f64>());
}

Result<f64, std::string> numberOr(const Json &json, std::string_view key, f64 fallback, const std::string &what) {
    return json.contains(key) ? number(json, key, what) : Result<f64, std::string>(Ok(fallback));
}

Result<std::filesystem::path, std::string> sourceUri(const Json &json, std::string_view extension) {
    const auto found = json.find("source");
    const std::filesystem::path uri = found != json.end() && found->is_string() ? found->get<std::string>() : "";
    const bool below = !uri.empty() && !uri.is_absolute() && !uri.has_root_name() && !uri.has_root_directory() &&
                       std::none_of(uri.begin(), uri.end(),
                                    [](const std::filesystem::path &part) { return part == ".." || part == "."; });
    if (!below || uri.extension() != extension) {
        return Err("source must be the relative uri of a " + std::string(extension) + " below the document");
    }
    return Ok(uri);
}

bool positiveCount(const Json &value) {
    return value.is_number_integer() && value.get<i64>() > 0 && value.get<i64>() <= 0xFFFFFFFFLL;
}

namespace {

/// The rotation a document's quaternion `(w, x, y, z)` reads as.
Result<utils::Rotation<f64, 3>, std::string> readRotation(const Eigen::Vector4d &wxyz) {
    const Eigen::Quaterniond turn(wxyz[0], wxyz[1], wxyz[2], wxyz[3]);
    if (!(turn.norm() > 0.0)) {
        return Err(std::string("needs a nonzero rotation quaternion"));
    }
    auto made = utils::Rotation<f64, 3>::from(turn.normalized().toRotationMatrix());
    if (!made) {
        return Err(std::string("has a rotation that is not one"));
    }
    return Ok(made.unwrap());
}

Result<utils::Rotation<f64, 3>, std::string> rotation(const Json &json, const std::string &what) {
    if (!json.contains("rotation")) {
        return Ok(utils::Rotation<f64, 3>());
    }
    auto parsed = numbers<4>(json, "rotation", what);
    if (!parsed) {
        return Err(std::move(parsed).unwrap_err());
    }
    auto made = readRotation(parsed.unwrap());
    if (!made) {
        return Err(what + " " + made.unwrap_err());
    }
    return Ok(made.unwrap());
}

Result<Eigen::Vector3d, std::string> translation(const Json &json, const std::string &what) {
    return json.contains("translation")
               ? numbers<3>(json, "translation", what)
               : Result<Eigen::Vector3d, std::string>(Ok(Eigen::Vector3d(Eigen::Vector3d::Zero())));
}

template <typename Made> Result<SpaceTransform, std::string> made(Made transform, const std::string &what) {
    if (!transform) {
        return Err(what + " has an invalid transform: " + utils::describe(transform.unwrap_err()));
    }
    return Ok(SpaceTransform(transform.unwrap()));
}

/// `value` to 15 significant digits, which drops the conversion noise a quaternion read back from a matrix carries,
/// so documents read `0.707106781186548` rather than `0.70710678118654746`.
f64 rounded(f64 value) {
    std::array<char, 32> text{};
    std::snprintf(text.data(), text.size(), "%.15g", value);
    return std::strtod(text.data(), nullptr);
}

void writeRotation(OrderedJson &json, const utils::Rotation<f64, 3> &rotation) {
    Eigen::Quaterniond turn(rotation.matrix());
    turn.normalize();
    if (turn.w() < 0.0) {
        turn.coeffs() = -turn.coeffs();
    }
    if (!turn.isApprox(Eigen::Quaterniond::Identity(), 0.0)) {
        json["rotation"] = {rounded(turn.w()), rounded(turn.x()), rounded(turn.y()), rounded(turn.z())};
    }
}

} // namespace

Result<utils::RigidTransform<f64, 3>, std::string> parseRigid(const Json &json, const std::string &what) {
    auto turn = rotation(json, what);
    auto shift = translation(json, what);
    if (!turn || !shift) {
        return Err(!turn ? turn.unwrap_err() : shift.unwrap_err());
    }
    auto place = utils::RigidTransform<f64, 3>::from(turn.unwrap(), shift.unwrap());
    if (!place) {
        return Err(what + " has a transform that is not rigid");
    }
    return Ok(place.unwrap());
}

Result<SpaceTransform, std::string> parseTransform(const Json &json, const std::string &what) {
    auto shift = translation(json, what);
    if (!shift) {
        return Err(std::move(shift).unwrap_err());
    }
    if (json.contains("linear")) {
        if (json.contains("rotation") || json.contains("scale")) {
            return Err(what + " gives linear with a rotation or scale");
        }
        const Json &rows = json.at("linear");
        Eigen::Matrix3d linear;
        if (!rows.is_array() || rows.size() != 3) {
            return Err(what + " needs linear of three rows of three numbers");
        }
        for (usize row = 0; row < 3; ++row) {
            auto values = numbers<3>(Json{{"row", rows[row]}}, "row", what + " linear");
            if (!values) {
                return Err(std::move(values).unwrap_err());
            }
            linear.row(static_cast<Eigen::Index>(row)) = values.unwrap().transpose();
        }
        return made(utils::AffineTransform<f64, 3>::from(linear, shift.unwrap()), what);
    }
    auto turn = rotation(json, what);
    if (!turn) {
        return Err(std::move(turn).unwrap_err());
    }
    const auto scale = json.find("scale");
    if (scale == json.end()) {
        return made(utils::RigidTransform<f64, 3>::from(turn.unwrap(), shift.unwrap()), what);
    }
    if (scale->is_number()) {
        return made(utils::SimilarityTransform<f64, 3>::from(turn.unwrap(), scale->get<f64>(), shift.unwrap()), what);
    }
    auto per_axis = numbers<3>(json, "scale", what);
    if (!per_axis) {
        return Err(what + " needs scale of a number or three numbers");
    }
    return made(utils::VectorScaleTransform<f64, 3>::from(turn.unwrap(), per_axis.unwrap(), shift.unwrap()), what);
}

void writeTransform(OrderedJson &json, const SpaceTransform &transform) {
    std::visit(
        [&](const auto &value) {
            using T = std::decay_t<decltype(value)>;
            if (!value.translation().isZero(0.0)) {
                json["translation"] = array(value.translation());
            }
            if constexpr (std::is_same_v<T, utils::AffineTransform<f64, 3>>) {
                OrderedJson rows = OrderedJson::array();
                for (Eigen::Index row = 0; row < 3; ++row) {
                    rows.push_back(array(Eigen::Vector3d(value.linear().row(row).transpose())));
                }
                json["linear"] = std::move(rows);
            } else {
                writeRotation(json, value.rotation());
                if constexpr (std::is_same_v<T, utils::SimilarityTransform<f64, 3>>) {
                    json["scale"] = value.scale();
                } else if constexpr (std::is_same_v<T, utils::VectorScaleTransform<f64, 3>>) {
                    json["scale"] = array(value.scale());
                }
            }
        },
        transform);
}

Result<physics::Interval, std::string> interval(const Json &json, std::string_view key, const std::string &what) {
    auto values = numbers<2>(json, key, what);
    if (!values || !(values.unwrap()[0] <= values.unwrap()[1])) {
        return Err(what + " needs " + std::string(key) + " of an ordered pair of finite numbers");
    }
    return Ok(physics::Interval{values.unwrap()[0], values.unwrap()[1]});
}

OrderedJson intervalJson(const physics::Interval &interval) { return {interval.lower, interval.upper}; }

Result<physics::SoftConstraint, std::string> softConstraint(const Json &json, const std::string &what) {
    if (auto keys = onlyKeys(json, {"solref", "solimp", "impratio"}, what); !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    physics::SoftConstraint softness;
    if (json.contains("solref")) {
        auto solref = numbers<2>(json, "solref", what);
        if (!solref) {
            return Err(std::move(solref).unwrap_err());
        }
        softness.solref = {solref.unwrap()[0], solref.unwrap()[1]};
    }
    if (json.contains("solimp")) {
        auto solimp = numbers<5>(json, "solimp", what);
        if (!solimp) {
            return Err(std::move(solimp).unwrap_err());
        }
        std::copy(solimp.unwrap().data(), solimp.unwrap().data() + 5, softness.solimp.begin());
    }
    auto impratio = numberOr(json, "impratio", softness.impratio, what);
    if (!impratio) {
        return Err(std::move(impratio).unwrap_err());
    }
    softness.impratio = impratio.unwrap();
    if (!softness.validReference() || !softness.validImpedance()) {
        return Err(what + " is not a soft constraint MuJoCo accepts");
    }
    return Ok(softness);
}

OrderedJson softConstraintJson(const physics::SoftConstraint &softness) {
    return {{"solref", softness.solref}, {"solimp", softness.solimp}, {"impratio", softness.impratio}};
}

OrderedJson keepAuthored(const Json &authored, OrderedJson written) {
    if (written.is_number() && authored.is_number()) {
        const f64 was = authored.get<f64>();
        const f64 now = written.get<f64>();
        const f64 scale = std::max({1.0, std::abs(was), std::abs(now)});
        return std::abs(was - now) <= 1e-9 * scale ? OrderedJson(authored) : written;
    }
    if (written.is_object() && authored.is_object()) {
        for (auto &[key, value] : written.items()) {
            if (const auto found = authored.find(key); found != authored.end()) {
                value = keepAuthored(*found, std::move(value));
            }
        }
        return written;
    }
    if (written.is_array() && authored.is_array() && written.size() == authored.size()) {
        for (usize index = 0; index < written.size(); ++index) {
            written[index] = keepAuthored(authored[index], std::move(written[index]));
        }
    }
    return written;
}

bool sameDocument(const Json &authored, const OrderedJson &written) {
    return Json(keepAuthored(authored, written)) == authored;
}

} // namespace vernon::document

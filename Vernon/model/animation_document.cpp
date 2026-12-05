#include "model/animation_document.h"

#include "asset/asset_document.h"
#include "model/document_json.h"

namespace vernon {
namespace {

constexpr i64 animation_document_version = 1;

using Keys = Eigen::Matrix<f32, Eigen::Dynamic, Eigen::Dynamic>;

void putKeys(BinarySerializer &out, const std::vector<Eigen::VectorXf> &values, Eigen::Index dimension) {
    Keys matrix(dimension, static_cast<Eigen::Index>(values.size()));
    for (usize key = 0; key < values.size(); ++key) {
        matrix.col(static_cast<Eigen::Index>(key)) = values[key];
    }
    out << matrix;
}

std::vector<Eigen::VectorXf> takeKeys(ArtifactDecoder &in, Eigen::Index dimension) {
    const auto matrix = in.take<Keys>();
    if (!in.failed() && matrix.cols() > 0 && matrix.rows() != dimension) {
        in.fail("an animation channel's values are not of its transform's dimension");
    }
    std::vector<Eigen::VectorXf> values(static_cast<usize>(matrix.cols()));
    for (usize key = 0; key < values.size(); ++key) {
        values[key] = matrix.col(static_cast<Eigen::Index>(key));
    }
    return values;
}

Eigen::Index dimensionOf(TransformChannel channel) { return channel == TransformChannel::Rotation ? 4 : 3; }

} // namespace

Result<Unit, std::string> SourceAnimation::validate() const { return AnimationAsset{"", channels}.validate(); }

Result<Unit, std::string> encodeSource(BinarySerializer &out, const SourceAnimation &animation) {
    putCount(out, animation.channels.size());
    for (const AnimationAsset::Channel &channel : animation.channels) {
        const KeyFrame &keys = channel.key_frame;
        const Eigen::Index dimension = dimensionOf(keys.channel);
        out << channel.joint << static_cast<u8>(keys.interpolation) << static_cast<u8>(keys.channel) << keys.timeStamp;
        putKeys(out, keys.transform, dimension);
        if (keys.interpolation == InterpolationType::CubicSpline) {
            putKeys(out, keys.in_tangent, dimension);
            putKeys(out, keys.out_tangent, dimension);
        }
    }
    return Ok(unit);
}

void decodeSource(ArtifactDecoder &in, SourceAnimation &animation, u16 /*version*/) {
    for (usize index = 0, count = in.count(); index < count && !in.failed(); ++index) {
        AnimationAsset::Channel &channel = animation.channels.emplace_back();
        channel.joint = in.take<std::string>();
        const u8 interpolation = in.take<u8>();
        const u8 transform = in.take<u8>();
        if (interpolation > static_cast<u8>(InterpolationType::CubicSpline) ||
            transform > static_cast<u8>(TransformChannel::Rotation)) {
            in.fail("an animation channel has an unknown interpolation or transform");
            return;
        }
        KeyFrame &keys = channel.key_frame;
        keys.interpolation = static_cast<InterpolationType>(interpolation);
        keys.channel = static_cast<TransformChannel>(transform);
        keys.timeStamp = in.take<std::vector<f32>>();
        const Eigen::Index dimension = dimensionOf(keys.channel);
        keys.transform = takeKeys(in, dimension);
        if (keys.interpolation == InterpolationType::CubicSpline) {
            keys.in_tangent = takeKeys(in, dimension);
            keys.out_tangent = takeKeys(in, dimension);
        }
    }
}

Result<AnimationDocument, std::string> AnimationDocument::parse(const nlohmann::json &json) {
    if (auto header = asset::checkDocument(json, "animation", animation_document_version,
                                           {"schema_version", "type", "id", "name", "source"});
        !header) {
        return Err(std::move(header).unwrap_err());
    }
    AnimationDocument document;
    auto id = asset::parseAssetId(json, "id");
    if (!id) {
        return Err(std::move(id).unwrap_err());
    }
    document.id = id.unwrap();
    if (json.contains("name")) {
        if (!json.at("name").is_string()) {
            return Err(std::string("name must be a string"));
        }
        document.name = json.at("name").get<std::string>();
    }
    auto source = document::sourceUri(json, SourceType<SourceAnimation>::extension);
    if (!source) {
        return Err(std::move(source).unwrap_err());
    }
    document.source = source.unwrap();
    return Ok(std::move(document));
}

nlohmann::ordered_json AnimationDocument::json() const {
    nlohmann::ordered_json json = {
        {"schema_version", animation_document_version}, {"type", "animation"}, {"id", id.string()}};
    if (!name.empty()) {
        json["name"] = name;
    }
    json["source"] = source.generic_string();
    return json;
}

Result<AnimationAsset, std::string> cookAnimation(const AnimationDocument &document, const SourceAnimation &source) {
    AnimationAsset asset{document.name, source.channels};
    if (auto valid = asset.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    return Ok(std::move(asset));
}

} // namespace vernon

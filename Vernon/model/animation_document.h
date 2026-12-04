#ifndef VERNON_MODEL_ANIMATION_DOCUMENT_H
#define VERNON_MODEL_ANIMATION_DOCUMENT_H

#include "asset/source_file.h"
#include "model/model_assets.h"

#include <nlohmann/json.hpp>

#include <filesystem>
#include <string>
#include <string_view>

namespace vernon {

inline constexpr std::string_view animation_document_suffix = ".animation.json";

/// An animation asset's source data (assets/design.md, "Layer rule"), the `.vanimation` beside its
/// `.animation.json`: the keys import read for each joint channel, before any compression a cook may apply.
struct SourceAnimation {
    std::vector<AnimationAsset::Channel> channels;

    /// The channels are what an animation asset holds (`AnimationAsset::validate`).
    Result<Unit, std::string> validate() const;
};

template <> struct SourceType<SourceAnimation> {
    static constexpr std::string_view extension = ".vanimation";
    static constexpr u32 magic = 0x53414E56; // "VNAS"
    static constexpr u16 version = 1;
    static constexpr u16 oldest = 1;
};

/// Per channel its joint, interpolation (0 linear, 1 step, 2 cubic spline), transform (0 translation, 1 scale,
/// 2 rotation as x, y, z, w), key times, and values as one matrix of a column per key, then for a cubic spline the
/// in- and out-tangents likewise.
Result<Unit, std::string> encodeSource(BinarySerializer &out, const SourceAnimation &animation);
void decodeSource(ArtifactDecoder &in, SourceAnimation &animation, u16 version);

/// A `*.animation.json` document, an animation asset in Layer 2:
///
/// `{schema_version: 1, type: "animation", id, name?, source}` where `name` is the clip's and `source` the relative
/// uri of its `.vanimation`. Channels name joints rather than index them, so the animation plays on every skeleton
/// with those joints.
struct AnimationDocument {
    asset::AssetId id;
    std::string name;
    std::filesystem::path source;

    static Result<AnimationDocument, std::string> parse(const nlohmann::json &json);
    nlohmann::ordered_json json() const;
};

/// The animation asset `document` cooks to from `source`, its `.vanimation`.
Result<AnimationAsset, std::string> cookAnimation(const AnimationDocument &document, const SourceAnimation &source);

} // namespace vernon

#endif

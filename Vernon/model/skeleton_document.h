#ifndef VERNON_MODEL_SKELETON_DOCUMENT_H
#define VERNON_MODEL_SKELETON_DOCUMENT_H

#include "model/model_assets.h"

#include <nlohmann/json.hpp>

#include <string>
#include <string_view>

namespace vernon {

inline constexpr std::string_view skeleton_document_suffix = ".skeleton.json";

/// A `*.skeleton.json` document, a skeleton asset in Layer 2, all of it JSON as a skeleton is small:
///
/// `{schema_version: 1, type: "skeleton", id, bones, loops?, tendons?, couplings?}` where
/// - a bone is `{name, parent?, joint?}` with a transform's keys (`document::parseTransform`) for its rest pose,
///   `parent` an earlier bone's name; its `joint` is `{name?, type?, axis?, range?, damping?, frictionloss?,
///   stiffness?, springref?, armature?}`, `type` one of "fixed", "revolute", "prismatic", "free", "affine" and "ball".
///   An absent joint, name or type is an affine joint named after the bone, as imported skeletons have;
/// - a loop is `{kind, link_a, link_b?, frame_a?, frame_b?, softness?}`, `kind` "weld" or "ball" and frames rigid;
/// - a tendon is `{name, joints, range?, stiffness?, spring?, damping?, frictionloss?, softness?}`, `joints` a list of
///   `{joint, coefficient}`;
/// - a coupling is `{kind, first, second?, polynomial?, softness?}`, `kind` "joint" or "tendon".
///
/// Values equal to their defaults are not written.
struct SkeletonDocument {
    asset::AssetId id;
    SkeletonAsset skeleton;

    static Result<SkeletonDocument, std::string> parse(const nlohmann::json &json);
    nlohmann::ordered_json json() const;
};

} // namespace vernon

#endif

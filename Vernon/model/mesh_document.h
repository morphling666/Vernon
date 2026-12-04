#ifndef VERNON_MODEL_MESH_DOCUMENT_H
#define VERNON_MODEL_MESH_DOCUMENT_H

#include "model/source_mesh.h"

#include <nlohmann/json.hpp>

#include <filesystem>
#include <map>
#include <string>
#include <string_view>

namespace vernon {

inline constexpr std::string_view mesh_document_suffix = ".mesh.json";

/// How a cook derives what drawing needs from a mesh's source, for a mesh lacking its own attributes (`buildMesh`).
struct MeshBuildSettings {
    /// Corner normals are smooth across edges whose faces are at most this many degrees apart.
    f64 crease_angle{60.0};

    bool operator==(const MeshBuildSettings &other) const { return crease_angle == other.crease_angle; }
};

/// A `*.mesh.json` document, a mesh asset in Layer 2 (assets/design.md, "Asset documents"):
///
/// `{schema_version: 1, type: "mesh", id, source, draw?, materials?, build?}` where `source` is the relative uri of its
/// `.vmesh` (`SourceMesh`), `materials` maps a slot to the material instance it draws unless a renderer overrides it,
/// and `build` is `{crease_angle?}` in degrees. A slot is named by its name in the source's `material_slot_names`, or
/// else by its index in decimal. A skinned mesh names its bones in its source rather than a skeleton, so it binds to
/// any skeleton with those bones. A mesh with `draw` false is only what other assets are made of, such as the
/// surface a collider is cut from (`MeshShape`): it has no cooked form, so it needs nothing drawing does.
struct MeshDocument {
    asset::AssetId id;
    std::filesystem::path source;
    bool draw{true};
    std::map<std::string, asset::AssetId> materials;
    MeshBuildSettings build;

    static Result<MeshDocument, std::string> parse(const nlohmann::json &json);
    nlohmann::ordered_json json() const;
};

/// The mesh asset `document` cooks to from `source`, its `.vmesh`: built with `document.build`, its slots' materials
/// found by name in the source.
Result<MeshAsset, std::string> cookMesh(const MeshDocument &document, const SourceMesh &source);

} // namespace vernon

#endif

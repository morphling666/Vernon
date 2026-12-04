#ifndef VERNON_MODEL_MODEL_IMPORT_H
#define VERNON_MODEL_MODEL_IMPORT_H

#include "asset/source_file.h"
#include "model/import/imported_scene.h"
#include "model/model_assets.h"
#include "render/material/asset/material_asset.h"

#include <nlohmann/json.hpp>

#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <string>
#include <system_error>
#include <vector>

namespace vernon {

/// Where an import's assets came from, which its prefab records for people and tools and no cook reads
/// (assets/design.md, "Import").
struct ImportProvenance {
    /// The file as the import was given it.
    std::string source;
    /// FNV-1a 64 of the file's bytes.
    u64 content_hash{0};
    /// What read the file, such as "gltf", "obj" or "assimp".
    std::string importer;
    nlohmann::json options = nlohmann::json::object();

    nlohmann::ordered_json json() const;
};

/// Writes one import's Layer 2 files below its staging folder (`importInto`), each named by the id of the asset it
/// holds: a part `<id>/<path>` at `<path>`, the import's own asset `<id>` by the last part of its id.
class ImportWriter {
public:
    ImportWriter(asset::AssetId id, std::filesystem::path staging) : id_(std::move(id)), staging_(std::move(staging)) {}

    asset::AssetId part(std::string_view directory, std::string_view leaf) const {
        return asset::AssetId(id_.string() + "/" + std::string(directory) + "/" + std::string(leaf));
    }

    /// The path of `id`'s file with `suffix`, relative to the folder: a part's path below the import's id, the
    /// import's own asset by the last part of its id.
    Result<std::filesystem::path, std::string> relative(const asset::AssetId &id, std::string_view suffix) const {
        const std::string &text = id.string();
        const std::string prefix = id_.string() + "/";
        if (text == id_.string()) {
            return Ok(std::filesystem::path(text.substr(text.rfind('/') + 1) + std::string(suffix)));
        }
        if (text.rfind(prefix, 0) != 0) {
            return Err("asset " + text + " is not a part of " + id_.string());
        }
        return Ok(std::filesystem::path(text.substr(prefix.size()) + std::string(suffix)));
    }

    Result<std::filesystem::path, std::string> bytes(const std::filesystem::path &relative, const std::string &data) {
        const std::filesystem::path path = staging_ / relative;
        std::error_code error;
        std::filesystem::create_directories(path.parent_path(), error);
        if (error) {
            return Err("cannot create " + path.parent_path().string() + ": " + error.message());
        }
        std::ofstream output(path, std::ios::binary | std::ios::trunc);
        if (!output.write(data.data(), static_cast<std::streamsize>(data.size()))) {
            return Err("cannot write " + path.string());
        }
        files_.push_back(relative);
        return Ok(path);
    }

    Result<std::filesystem::path, std::string> json(const asset::AssetId &id, std::string_view suffix,
                                                    const nlohmann::ordered_json &json) {
        auto path = relative(id, suffix);
        if (!path) {
            return Err(std::move(path).unwrap_err());
        }
        return bytes(path.unwrap(), json.dump(2) + "\n");
    }

    template <typename T> Result<std::filesystem::path, std::string> source(const asset::AssetId &id, const T &asset) {
        auto path = relative(id, SourceType<T>::extension);
        auto data = encodeSourceBytes(asset);
        if (!path || !data) {
            return Err(id.string() + ": " + (!path ? path.unwrap_err() : data.unwrap_err()));
        }
        return bytes(path.unwrap(), data.unwrap());
    }

    const asset::AssetId &id() const { return id_; }

    /// The material as an instance of the lit material, or of a masked one written beside it, with its images as
    /// textures beside copies of them; images of equal content and options share one.
    Result<asset::AssetId, std::string> material(const ImportedMaterial &material);
    /// `part` as its `.vmesh` and the `.mesh.json` naming it, its materials keyed by slot name where the name is the
    /// slot's alone.
    Result<Unit, std::string> mesh(const asset::AssetId &id, MeshPart part, bool draw = true);
    Result<Unit, std::string> skeleton(const asset::AssetId &id, const SkeletonAsset &skeleton);
    /// `animation` as its `.vanimation` and the `.animation.json` naming it.
    Result<Unit, std::string> animation(const asset::AssetId &id, const AnimationAsset &animation);

    /// Records something of the source the import leaves out or changes.
    void warn(std::string warning) { warnings_.push_back(std::move(warning)); }

    const std::vector<std::filesystem::path> &files() const { return files_; }
    const std::vector<std::string> &warnings() const { return warnings_; }

private:
    Result<render::material::MaterialTexture, std::string> texture(const ImportedTexture &texture);

    asset::AssetId id_;
    std::filesystem::path staging_;
    std::vector<std::filesystem::path> files_;
    std::vector<std::string> warnings_;
    std::map<u64, asset::AssetId> textures_;
    LeafNames texture_leaves_;
    LeafNames material_leaves_;
};

/// What an import wrote, relative to its folder, and what it left out or changed of its source.
struct ImportResult {
    std::vector<std::filesystem::path> files;
    std::vector<std::string> warnings;
};

/// Runs one import into the new folder `folder` (assets/design.md, "Import"): `write` writes the assets of `id` into a
/// staging folder beside `folder`, which is read back and cooked in memory before it becomes `folder`, so a failed
/// import leaves nothing behind and cannot write what the cook rejects. An existing `folder` is an error unless
/// `replace`, which deletes it, losing its edits.
Result<ImportResult, std::string> importInto(const asset::AssetId &id, const std::filesystem::path &folder,
                                             bool replace,
                                             const std::function<Result<Unit, std::string>(ImportWriter &)> &write);

/// Imports `scene` as the Layer 2 assets of id `id` into the new folder `folder` (`importInto`): the prefab composing
/// them as `<folder>/<leaf>.prefab.json`, `<leaf>` the last part of `id`, recording `provenance`, and each part
/// `<id>/<path>` at `<folder>/<path>`: meshes as `.mesh.json` and `.vmesh`, skeletons as `.skeleton.json`, animations
/// as `.animation.json` and `.vanimation`, material instances (and the masked materials they derive from) as their
/// documents, and images as `.texture.json` beside a copy of the image. The `AssetService` must serve the built-in lit
/// materials.
Result<ImportResult, std::string> importScene(const ImportedScene &scene, const asset::AssetId &id,
                                              const std::filesystem::path &folder, const ImportProvenance &provenance,
                                              bool replace);

} // namespace vernon

#endif

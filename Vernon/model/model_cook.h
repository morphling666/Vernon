#ifndef VERNON_SCENE_MODEL_COOK_H
#define VERNON_SCENE_MODEL_COOK_H

#include "asset/artifact.h"
#include "asset/asset_handle.h"
#include "model/model_assets.h"
#include "render/material/asset/surface_material.h"

#include <nlohmann/json.hpp>

#include <filesystem>
#include <functional>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace vernon {

inline constexpr std::string_view model_manifest_suffix = ".model.json";

/// An authored `*.model.json`: the model `id` cooks from the model file `source`, relative to the manifest.
struct ModelManifest {
    asset::AssetId id;
    std::filesystem::path source;
    std::filesystem::path manifest_path;

    static Result<ModelManifest, std::string> parse(const std::filesystem::path &manifest_path);
};

/// A kind of file cooks write, which pruning may remove. `hash` reads the content hash an artifact records; a
/// document has none and is current while it exists.
struct CookedFileType {
    std::string_view suffix;
    Result<u64, std::string> (*hash)(const std::filesystem::path &path){nullptr};
};

/// Writes the assets of one manifest below the output root, each at its id, and lists what it wrote.
class CookWriter {
public:
    CookWriter(asset::AssetId id, std::filesystem::path output_root, u64 content_hash)
        : id_(std::move(id)), output_root_(std::move(output_root)), content_hash_(content_hash) {}

    const asset::AssetId &id() const { return id_; }
    /// `<id>/<directory>/<leaf>`, the id of a part of the manifest's asset.
    asset::AssetId part(std::string_view directory, std::string_view leaf) const;

    template <typename T> Result<Unit, std::string> write(const asset::AssetId &id, const T &asset) {
        const std::filesystem::path path = file(id, ArtifactType<T>::extension);
        if (auto created = createParent(path); !created) {
            return created;
        }
        if (auto written = writeArtifact(asset, content_hash_, path); !written) {
            return written;
        }
        outputs_.push_back(path);
        return Ok(unit);
    }
    Result<Unit, std::string> writeJson(const asset::AssetId &id, std::string_view suffix,
                                        const nlohmann::ordered_json &json);
    /// The material as an instance of the lit material, or of a masked one written beside it, with its images as
    /// cooked textures; images of equal content and options share one. Leaves are unique across the manifest.
    Result<asset::AssetId, std::string> material(const ImportedMaterial &material);
    /// Writes the meshes, skeletons and animations `scene` splits into under `id` (`splitScene`), with its materials,
    /// and returns the prefab placing them, which it does not write.
    Result<PrefabAsset, std::string> scene(const ImportedScene &scene, const asset::AssetId &id);

    /// Records something of the source the cook leaves out.
    void warn(std::string message) { warnings_.push_back(std::move(message)); }

    const std::vector<std::filesystem::path> &outputs() const { return outputs_; }
    const std::vector<std::string> &warnings() const { return warnings_; }

private:
    std::filesystem::path file(const asset::AssetId &id, std::string_view suffix) const;
    static Result<Unit, std::string> createParent(const std::filesystem::path &path);
    Result<render::material::MaterialTexture, std::string> texture(const ImportedTexture &texture);

    asset::AssetId id_;
    std::filesystem::path output_root_;
    u64 content_hash_;
    std::vector<std::filesystem::path> outputs_;
    std::vector<std::string> warnings_;
    std::map<u64, asset::AssetId> textures_;
    LeafNames texture_leaves_;
    LeafNames material_leaves_;
};

/// One authored manifest: what cooks it, and the directories whose every file its outputs follow from besides the
/// manifest itself.
struct CookJob {
    asset::AssetId id;
    std::filesystem::path manifest_path;
    std::vector<std::filesystem::path> inputs;
    std::function<Result<Unit, std::string>(CookWriter &writer)> cook;
};

/// A kind of authored manifest: `*<manifest_suffix>` documents, each recorded as `<id>.<type>.cooked.json`. `version`
/// changes whenever the kind's outputs change for unchanged sources; `outputs` are the file types its cooks write
/// beyond those of `CookWriter`.
struct CookKind {
    std::string_view manifest_suffix;
    std::string type;
    u32 version{1};
    std::vector<CookedFileType> outputs;
    std::function<Result<CookJob, std::string>(const std::filesystem::path &manifest_path)> parse;
};

/// `*.model.json`: the split assets as `<id>.cooked.vprefab` and the parts under `<id>/`, their material instances, the
/// masked materials they derive from, and their images as cooked textures.
CookKind modelCookKind();

struct CookSummary {
    usize compiled{0};
    usize up_to_date{0};
    usize removed{0};
    /// What the manifests cooked this time left out, each prefixed with its manifest.
    std::vector<std::string> warnings;
};

/// Cooks every manifest of `kinds` under `source_roots` into `output_root`, which no other cook may write into or
/// under. Ids are unique across the roots, and none is under another, as parts are named under their manifest's id. A
/// manifest whose file, inputs and lit parent materials are unchanged is not cooked again. Everything is cooked before
/// the files no manifest produced are removed, so a failed cook leaves the previous outputs loadable. The
/// `AssetService` must serve the built-in lit materials.
Result<CookSummary, std::string> cookAssets(const std::vector<std::filesystem::path> &source_roots,
                                            const std::filesystem::path &output_root,
                                            const std::vector<CookKind> &kinds);

} // namespace vernon

#endif

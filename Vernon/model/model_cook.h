#ifndef VERNON_SCENE_MODEL_COOK_H
#define VERNON_SCENE_MODEL_COOK_H

#include "asset/artifact.h"
#include "asset/asset_handle.h"
#include "model/mesh_document.h"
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

/// A kind of file cooks write, which pruning may remove. `hash` reads the content hash an artifact records; a
/// document has none and is current while it exists.
struct CookedFileType {
    std::string_view suffix;
    Result<u64, std::string> (*hash)(const std::filesystem::path &path){nullptr};
};

/// The Layer 2 documents of a cook's source roots that other documents' cooks read, by id: mesh documents, whose
/// source a prefab's collider recipes and deformables are made from.
struct CookSources {
    std::map<std::string, std::filesystem::path> meshes;

    /// The mesh document of `id` and its source; none when no source root holds it.
    Option<Result<std::pair<MeshDocument, SourceMesh>, std::string>> mesh(const asset::AssetId &id) const;
    /// The mesh asset of `id` as its cook makes it: from its Layer 2 document when a source root holds one, else as
    /// the `AssetService` serves it.
    Result<asset::AssetHandle<MeshAsset>, std::string> cookedMesh(const asset::AssetId &id) const;
    /// The source surface of mesh `id`: its Layer 2 source when a source root holds it, else the surface its served
    /// cooked asset draws.
    Result<geometry::SurfaceMesh, std::string> surface(const asset::AssetId &id) const;
    /// The files `id`'s cook reads: its document and source when a source root holds it, else none.
    std::vector<std::filesystem::path> files(const asset::AssetId &id) const;
};

/// Writes the assets of one manifest below the output root, each at its id, and lists what it wrote.
class CookWriter {
public:
    CookWriter(asset::AssetId id, std::filesystem::path output_root, u64 content_hash,
               const CookSources *sources = nullptr)
        : id_(std::move(id)), output_root_(std::move(output_root)), content_hash_(content_hash), sources_(sources) {}

    const asset::AssetId &id() const { return id_; }
    /// What the cook's source roots hold; empty outside a cook of source roots.
    const CookSources &sources() const { return sources_ != nullptr ? *sources_ : no_sources_; }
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
    /// Records something of the source the cook leaves out.
    void warn(std::string message) { warnings_.push_back(std::move(message)); }

    const std::vector<std::filesystem::path> &outputs() const { return outputs_; }
    const std::vector<std::string> &warnings() const { return warnings_; }

private:
    std::filesystem::path file(const asset::AssetId &id, std::string_view suffix) const;
    static Result<Unit, std::string> createParent(const std::filesystem::path &path);

    asset::AssetId id_;
    std::filesystem::path output_root_;
    u64 content_hash_;
    const CookSources *sources_;
    inline static const CookSources no_sources_{};
    std::vector<std::filesystem::path> outputs_;
    std::vector<std::string> warnings_;
};

/// One authored manifest: what cooks it, and the files and directories (every file under them) its outputs follow from
/// besides the manifest itself.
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
    std::function<Result<CookJob, std::string>(const std::filesystem::path &manifest_path, const CookSources &sources)>
        parse;
};

struct CookSummary {
    usize compiled{0};
    usize up_to_date{0};
    usize removed{0};
    /// What the manifests cooked this time left out, each prefixed with its manifest.
    std::vector<std::string> warnings;
};

/// Cooks every manifest of `kinds` under `source_roots` into `output_root`, which no other cook may write into or
/// under. Ids are unique across the roots, and no two manifests write one file, which catches a part one cook names
/// under its id colliding with another manifest's asset. A
/// manifest whose file, inputs and lit parent materials are unchanged is not cooked again. Everything is cooked before
/// the files no manifest produced are removed, so a failed cook leaves the previous outputs loadable. The
/// `AssetService` must serve the built-in lit materials.
Result<CookSummary, std::string> cookAssets(const std::vector<std::filesystem::path> &source_roots,
                                            const std::filesystem::path &output_root,
                                            const std::vector<CookKind> &kinds);

} // namespace vernon

#endif

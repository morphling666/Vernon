#include "model/model_cook.h"

#include "asset/asset_document.h"
#include "asset/asset_service.h"
#include "model/import/importer.h"
#include "model/model.h"
#include "model/model_artifact.h"
#include "render/material/asset/material_asset.h"
#include "render/material/asset/surface_material.h"
#include "render/scene/mesh_geometry.h"
#include "render/texture/asset/texture_compiler.h"
#include "render/texture/asset/texture_cook.h"
#include "utils/file_io.h"
#include "utils/fnv_hash.h"

#include <algorithm>
#include <iterator>
#include <set>
#include <system_error>

namespace vernon {
namespace {

constexpr u32 cooked_record_version = 1;
constexpr std::string_view material_suffix = ".material.json";
constexpr std::string_view material_instance_suffix = ".material_instance.json";

bool endsWith(std::string_view text, std::string_view suffix) {
    return text.size() >= suffix.size() && text.substr(text.size() - suffix.size()) == suffix;
}

std::string recordSuffix(const CookKind &kind) { return "." + kind.type + ".cooked.json"; }

/// Artifact names before the `.cooked.` rename, and the records and documents of the model and robot kinds Layer 2
/// documents replaced (assets/design.md, "Migration"); physics materials and motors are Layer 2 documents now, read
/// from their authored root, so a copy in an output root would declare their ids twice. Pruning removes them so build
/// directories do not keep them; they are not cooked file types, so a record listing one is stale.
constexpr std::string_view legacy_artifact_suffixes[] = {".vmesh",
                                                         ".vtetmesh",
                                                         ".vpolyline",
                                                         ".vskeleton",
                                                         ".vanimation",
                                                         ".vprefab",
                                                         ".vcollider",
                                                         ".vbody",
                                                         ".vderived",
                                                         ".vtex",
                                                         ".model.cooked.json",
                                                         ".robot.cooked.json",
                                                         ".physics_material.json",
                                                         ".motor.json"};

bool legacyArtifact(const std::filesystem::path &path) {
    const std::string name = path.filename().string();
    return std::any_of(std::begin(legacy_artifact_suffixes), std::end(legacy_artifact_suffixes),
                       [&](std::string_view suffix) { return endsWith(name, suffix); });
}

/// What every cook may write, and what the kinds' cooks write beyond it.
std::vector<CookedFileType> cookedFileTypes(const std::vector<CookKind> &kinds) {
    std::vector<CookedFileType> types{{ArtifactType<MeshAsset>::extension, readArtifactHash<MeshAsset>},
                                      {ArtifactType<SkeletonAsset>::extension, readArtifactHash<SkeletonAsset>},
                                      {ArtifactType<AnimationAsset>::extension, readArtifactHash<AnimationAsset>},
                                      {ArtifactType<PrefabAsset>::extension, readArtifactHash<PrefabAsset>},
                                      {material_suffix},
                                      {material_instance_suffix},
                                      {render::cooked_texture_manifest_suffix},
                                      {render::texture_artifact_extension}};
    for (const CookKind &kind : kinds) {
        types.insert(types.end(), kind.outputs.begin(), kind.outputs.end());
    }
    return types;
}

/// Whether a cook writes files like `path`, so pruning may remove it, and its type when it does.
const CookedFileType *cookedType(const std::vector<CookedFileType> &types, const std::filesystem::path &path) {
    const std::string name = path.filename().string();
    const auto found = std::find_if(types.begin(), types.end(),
                                    [&](const CookedFileType &type) { return endsWith(name, type.suffix); });
    return found == types.end() ? nullptr : &*found;
}

/// Whether a cooked record names `relative` as an output: a path below the output root.
bool belowRoot(const std::filesystem::path &relative) {
    return !relative.empty() && relative.is_relative() && !relative.has_root_name() &&
           std::none_of(relative.begin(), relative.end(),
                        [](const std::filesystem::path &part) { return part == ".." || part == "."; });
}

/// The JSON of the lit materials recipes derive from, which masked materials copy and so must recook with.
Result<std::string, std::string> litParents() {
    std::string parents;
    for (const asset::AssetId &id : render::material::litMaterialParents()) {
        auto material = asset::AssetService::load<render::material::Material>(id);
        if (!material) {
            return Err("the cook needs " + id.string() + ": " + material.unwrap_err());
        }
        parents += material.unwrap()->json().dump();
    }
    return Ok(std::move(parents));
}

/// What a manifest's cooked outputs follow from: its kind and version, the artifact encoding, the manifest, every
/// file under its inputs (which hold what the sources reference, such as buffers, material libraries and images), and
/// the lit parents.
Result<u64, std::string> contentHash(const CookKind &kind, const CookJob &job, const std::string &parents) {
    u64 hash = utils::fnv_offset;
    utils::fnvBytes(hash, kind.type.data(), kind.type.size());
    utils::fnvValue(hash, kind.version);
    utils::fnvValue(hash, model_artifact_version);
    if (!utils::fnvFile(hash, job.manifest_path)) {
        return Err("cannot read " + job.manifest_path.string());
    }
    utils::fnvBytes(hash, parents.data(), parents.size());
    std::set<std::filesystem::path> inputs;
    for (const std::filesystem::path &input : job.inputs) {
        inputs.insert(input.lexically_normal());
    }
    for (const std::filesystem::path &directory : inputs) {
        if (std::filesystem::is_regular_file(directory)) {
            const std::string name = directory.lexically_relative(job.manifest_path.parent_path()).generic_string();
            utils::fnvValue(hash, static_cast<u64>(name.size()));
            utils::fnvBytes(hash, name.data(), name.size());
            if (!utils::fnvFile(hash, directory)) {
                return Err("cannot read " + directory.string());
            }
            continue;
        }
        std::vector<std::filesystem::path> files;
        std::error_code error;
        for (std::filesystem::recursive_directory_iterator entry(directory, error), end; !error && entry != end;
             entry.increment(error)) {
            if (entry->is_regular_file()) {
                files.push_back(entry->path());
            }
        }
        if (error) {
            return Err("cannot scan " + directory.string() + ": " + error.message());
        }
        std::sort(files.begin(), files.end());
        const std::string name = directory.lexically_relative(job.manifest_path.parent_path()).generic_string();
        utils::fnvValue(hash, static_cast<u64>(name.size()));
        utils::fnvBytes(hash, name.data(), name.size());
        for (const std::filesystem::path &file : files) {
            const std::string relative = file.lexically_relative(directory).generic_string();
            utils::fnvValue(hash, static_cast<u64>(relative.size()));
            utils::fnvBytes(hash, relative.data(), relative.size());
            if (!utils::fnvFile(hash, file)) {
                return Err("cannot read " + file.string());
            }
        }
    }
    return Ok(hash);
}

Result<Unit, std::string> writeText(const std::filesystem::path &path, const std::string &contents) {
    std::error_code error;
    std::filesystem::create_directories(path.parent_path(), error);
    if (error) {
        return Err("cannot create " + path.parent_path().string() + ": " + error.message());
    }
    return utils::writeFileIfChanged(path, contents);
}

/// The outputs `record` lists when it records a cook of `content_hash` whose outputs are all current.
Option<std::vector<std::filesystem::path>> currentOutputs(const std::filesystem::path &record,
                                                          const std::filesystem::path &output_root, u64 content_hash,
                                                          const std::vector<CookedFileType> &types) {
    auto text = utils::readFile(record);
    if (!text) {
        return none;
    }
    const nlohmann::json json = nlohmann::json::parse(text.unwrap(), nullptr, false);
    if (!json.is_object() || json.value("schema_version", 0U) != cooked_record_version ||
        json.value("content_hash", std::string()) != render::textureHashString(content_hash) ||
        !json.contains("outputs") || !json.at("outputs").is_array()) {
        return none;
    }
    std::vector<std::filesystem::path> outputs;
    for (const nlohmann::json &output : json.at("outputs")) {
        if (!output.is_string()) {
            return none;
        }
        const std::filesystem::path relative = output.get<std::string>();
        const std::filesystem::path path = (output_root / relative).lexically_normal();
        const CookedFileType *type = belowRoot(relative) ? cookedType(types, path) : nullptr;
        if (type == nullptr || !std::filesystem::is_regular_file(path)) {
            return none;
        }
        if (type->hash != nullptr) {
            auto hash = type->hash(path);
            if (!hash || hash.unwrap() != content_hash) {
                return none;
            }
        }
        outputs.push_back(path);
    }
    return outputs;
}

struct ScannedJob {
    const CookKind *kind;
    CookJob job;
};

Result<std::vector<ScannedJob>, std::string> scanManifests(const std::vector<std::filesystem::path> &source_roots,
                                                           const std::vector<CookKind> &kinds, CookSources &sources) {
    std::vector<std::pair<std::filesystem::path, const CookKind *>> paths;
    std::vector<std::filesystem::path> mesh_documents;
    for (const std::filesystem::path &root : source_roots) {
        if (!std::filesystem::is_directory(root)) {
            return Err("cook source root is not a directory: " + root.string());
        }
        std::error_code error;
        for (std::filesystem::recursive_directory_iterator entry(root, error), end; !error && entry != end;
             entry.increment(error)) {
            const std::string name = entry->path().filename().string();
            if (entry->is_regular_file() && endsWith(name, mesh_document_suffix)) {
                mesh_documents.push_back(entry->path());
            }
            for (const CookKind &kind : kinds) {
                if (entry->is_regular_file() && endsWith(name, kind.manifest_suffix)) {
                    paths.emplace_back(entry->path(), &kind);
                }
            }
        }
        if (error) {
            return Err("cannot scan cook sources " + root.string() + ": " + error.message());
        }
    }
    std::sort(mesh_documents.begin(), mesh_documents.end());
    for (const std::filesystem::path &path : mesh_documents) {
        auto id = asset::readDocument(path).and_then(
            [](const nlohmann::json &json) { return asset::parseAssetId(json, "id"); });
        if (!id) {
            return Err(path.string() + ": " + id.unwrap_err());
        }
        if (const auto [found, added] = sources.meshes.emplace(id.unwrap().string(), path); !added) {
            return Err("mesh " + id.unwrap().string() + " of " + path.string() + " is also declared by " +
                       found->second.string());
        }
    }
    std::sort(paths.begin(), paths.end());
    std::vector<ScannedJob> jobs;
    for (const auto &[path, kind] : paths) {
        auto job = kind->parse(path, sources);
        if (!job) {
            return Err(std::move(job).unwrap_err());
        }
        jobs.push_back({kind, std::move(job).unwrap()});
    }
    for (const ScannedJob &first : jobs) {
        for (const ScannedJob &second : jobs) {
            const std::string &a = first.job.id.string();
            const std::string &b = second.job.id.string();
            if (&first != &second && a == b && first.kind == second.kind) {
                return Err("asset " + b + " of " + second.job.manifest_path.string() + " is also declared by " +
                           first.job.manifest_path.string());
            }
        }
    }
    return Ok(std::move(jobs));
}

} // namespace

asset::AssetId CookWriter::part(std::string_view directory, std::string_view leaf) const {
    return asset::AssetId(id_.string() + "/" + std::string(directory) + "/" + std::string(leaf));
}

std::filesystem::path CookWriter::file(const asset::AssetId &id, std::string_view suffix) const {
    return (output_root_ / (id.string() + std::string(suffix))).lexically_normal();
}

Result<Unit, std::string> CookWriter::createParent(const std::filesystem::path &path) {
    std::error_code error;
    std::filesystem::create_directories(path.parent_path(), error);
    if (error) {
        return Err("cannot create " + path.parent_path().string() + ": " + error.message());
    }
    return Ok(unit);
}

Result<Unit, std::string> CookWriter::writeJson(const asset::AssetId &id, std::string_view suffix,
                                                const nlohmann::ordered_json &json) {
    const std::filesystem::path path = file(id, suffix);
    if (auto written = writeText(path, json.dump(2) + "\n"); !written) {
        return written;
    }
    outputs_.push_back(path);
    return Ok(unit);
}

Option<Result<std::pair<MeshDocument, SourceMesh>, std::string>> CookSources::mesh(const asset::AssetId &id) const {
    const auto found = meshes.find(id.string());
    if (found == meshes.end()) {
        return none;
    }
    auto document = asset::readDocument(found->second).and_then(MeshDocument::parse);
    if (!document) {
        return Result<std::pair<MeshDocument, SourceMesh>, std::string>(
            Err(found->second.string() + ": " + document.unwrap_err()));
    }
    auto source = readSource<SourceMesh>(found->second.parent_path() / document.unwrap().source);
    if (!source) {
        return Result<std::pair<MeshDocument, SourceMesh>, std::string>(Err(std::move(source).unwrap_err()));
    }
    return Result<std::pair<MeshDocument, SourceMesh>, std::string>(
        Ok(std::make_pair(std::move(document).unwrap(), std::move(source).unwrap())));
}

Result<asset::AssetHandle<MeshAsset>, std::string> CookSources::cookedMesh(const asset::AssetId &id) const {
    auto layer2 = mesh(id);
    if (!layer2) {
        return asset::AssetService::load<MeshAsset>(id);
    }
    if (!*layer2) {
        return Err(std::move(*layer2).unwrap_err());
    }
    auto cooked = cookMesh(layer2->unwrap().first, layer2->unwrap().second);
    if (!cooked) {
        return Err("mesh " + id.string() + ": " + cooked.unwrap_err());
    }
    return Ok(asset::AssetHandle<MeshAsset>(id, std::make_shared<MeshAsset>(std::move(cooked).unwrap())));
}

Result<geometry::SurfaceMesh, std::string> CookSources::surface(const asset::AssetId &id) const {
    if (auto layer2 = mesh(id)) {
        if (!*layer2) {
            return Err(std::move(*layer2).unwrap_err());
        }
        return Ok(std::move(layer2->unwrap().second.mesh));
    }
    auto loaded = asset::AssetService::load<MeshAsset>(id);
    if (!loaded) {
        return Err(std::move(loaded).unwrap_err());
    }
    return Ok(geometry::SurfaceMesh(*render::geometryMesh(loaded.unwrap()->geometry)));
}

std::vector<std::filesystem::path> CookSources::files(const asset::AssetId &id) const {
    const auto found = meshes.find(id.string());
    if (found == meshes.end()) {
        return {};
    }
    std::vector<std::filesystem::path> read{found->second};
    if (auto document = asset::readDocument(found->second).and_then(MeshDocument::parse)) {
        read.push_back(found->second.parent_path() / document.unwrap().source);
    }
    return read;
}

Result<CookSummary, std::string> cookAssets(const std::vector<std::filesystem::path> &source_roots,
                                            const std::filesystem::path &output_root,
                                            const std::vector<CookKind> &kinds) {
    CookSources sources;
    auto jobs = scanManifests(source_roots, kinds, sources);
    if (!jobs) {
        return Err(std::move(jobs).unwrap_err());
    }
    auto parents = litParents();
    if (!parents) {
        return Err(std::move(parents).unwrap_err());
    }
    std::vector<CookedFileType> types = cookedFileTypes(kinds);
    std::vector<std::string> record_suffixes;
    for (const CookKind &kind : kinds) {
        record_suffixes.push_back(recordSuffix(kind));
    }
    for (const std::string &suffix : record_suffixes) {
        types.push_back({suffix});
    }

    CookSummary summary;
    std::set<std::filesystem::path> produced;
    // The manifest that wrote each output, as two manifests writing one file would silently overwrite each other.
    std::map<std::filesystem::path, std::filesystem::path> written_by;
    for (const auto &[kind, job] : jobs.unwrap()) {
        auto hash = contentHash(*kind, job, parents.unwrap());
        if (!hash) {
            return Err(job.manifest_path.string() + ": " + hash.unwrap_err());
        }
        const std::filesystem::path record = (output_root / (job.id.string() + recordSuffix(*kind))).lexically_normal();
        Option<std::vector<std::filesystem::path>> outputs = currentOutputs(record, output_root, hash.unwrap(), types);
        if (outputs) {
            ++summary.up_to_date;
        } else {
            CookWriter writer(job.id, output_root, hash.unwrap(), &sources);
            if (auto cooked = job.cook(writer); !cooked) {
                return Err(job.manifest_path.string() + ": " + cooked.unwrap_err());
            }
            for (const std::string &warning : writer.warnings()) {
                summary.warnings.push_back(job.manifest_path.string() + ": " + warning);
            }
            std::vector<std::filesystem::path> written = writer.outputs();
            nlohmann::ordered_json listed = nlohmann::ordered_json::array();
            for (const std::filesystem::path &output : written) {
                listed.push_back(output.lexically_relative(output_root).generic_string());
            }
            // The record comes last, so an interrupted cook leaves the asset stale rather than seemingly current.
            const nlohmann::ordered_json json = {{"schema_version", cooked_record_version},
                                                 {"type", kind->type},
                                                 {"id", job.id.string()},
                                                 {"content_hash", render::textureHashString(hash.unwrap())},
                                                 {"outputs", std::move(listed)}};
            if (auto recorded = writeText(record, json.dump(2) + "\n"); !recorded) {
                return Err(std::move(recorded).unwrap_err());
            }
            outputs = std::move(written);
            ++summary.compiled;
        }
        for (const std::filesystem::path &output : *outputs) {
            if (const auto [found, added] = written_by.emplace(output, job.manifest_path); !added) {
                return Err(output.string() + " is written by both " + found->second.string() + " and " +
                           job.manifest_path.string());
            }
        }
        produced.insert(outputs->begin(), outputs->end());
        produced.insert(record);
    }

    std::vector<std::filesystem::path> stale;
    std::error_code error;
    for (std::filesystem::recursive_directory_iterator entry(output_root, error), end; !error && entry != end;
         entry.increment(error)) {
        const std::filesystem::path path = entry->path().lexically_normal();
        if (entry->is_regular_file() && (cookedType(types, path) != nullptr || legacyArtifact(path)) &&
            produced.count(path) == 0) {
            stale.push_back(path);
        }
    }
    if (error && std::filesystem::exists(output_root)) {
        return Err("cannot scan cooked assets " + output_root.string() + ": " + error.message());
    }
    for (const std::filesystem::path &path : stale) {
        if (std::filesystem::remove(path, error)) {
            ++summary.removed;
        } else if (error) {
            return Err("cannot remove stale cooked file " + path.string() + ": " + error.message());
        }
    }
    return Ok(summary);
}

} // namespace vernon

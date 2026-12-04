#include "model/model_cook.h"

#include "asset/asset_document.h"
#include "asset/asset_service.h"
#include "model/import/importer.h"
#include "model/model.h"
#include "model/model_artifact.h"
#include "render/material/asset/material_asset.h"
#include "render/material/asset/surface_material.h"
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

using render::material::MaterialTexture;

constexpr u32 model_manifest_version = 1;
constexpr u32 cooked_record_version = 1;
constexpr std::string_view material_suffix = ".material.json";
constexpr std::string_view material_instance_suffix = ".material_instance.json";

bool endsWith(std::string_view text, std::string_view suffix) {
    return text.size() >= suffix.size() && text.substr(text.size() - suffix.size()) == suffix;
}

std::string recordSuffix(const CookKind &kind) { return "." + kind.type + ".cooked.json"; }

/// Artifact names before the `.cooked.` rename (assets/design.md, "Migration"). Pruning removes them so build
/// directories do not keep them; they are not cooked file types, so a record listing one is stale.
constexpr std::string_view legacy_artifact_suffixes[] = {".vmesh",      ".vtetmesh", ".vpolyline", ".vskeleton",
                                                         ".vanimation", ".vprefab",  ".vcollider", ".vbody",
                                                         ".vderived",   ".vtex"};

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
    std::set<std::filesystem::path> directories;
    for (const std::filesystem::path &input : job.inputs) {
        directories.insert(input.lexically_normal());
    }
    for (const std::filesystem::path &directory : directories) {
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
                                                           const std::vector<CookKind> &kinds) {
    std::vector<std::pair<std::filesystem::path, const CookKind *>> paths;
    for (const std::filesystem::path &root : source_roots) {
        if (!std::filesystem::is_directory(root)) {
            return Err("cook source root is not a directory: " + root.string());
        }
        std::error_code error;
        for (std::filesystem::recursive_directory_iterator entry(root, error), end; !error && entry != end;
             entry.increment(error)) {
            const std::string name = entry->path().filename().string();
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
    std::sort(paths.begin(), paths.end());
    std::vector<ScannedJob> jobs;
    for (const auto &[path, kind] : paths) {
        auto job = kind->parse(path);
        if (!job) {
            return Err(std::move(job).unwrap_err());
        }
        jobs.push_back({kind, std::move(job).unwrap()});
    }
    for (const ScannedJob &first : jobs) {
        for (const ScannedJob &second : jobs) {
            const std::string &a = first.job.id.string();
            const std::string &b = second.job.id.string();
            if (&first != &second && (a == b || (b.size() > a.size() && b.compare(0, a.size() + 1, a + "/") == 0))) {
                return Err("asset " + b + " of " + second.job.manifest_path.string() +
                           (a == b ? " is also declared by " : " is named under the asset of ") +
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

Result<MaterialTexture, std::string> CookWriter::texture(const ImportedTexture &texture) {
    if (const auto *id = std::get_if<asset::AssetId>(&texture.source)) {
        return Ok(MaterialTexture{*id, texture.sampler});
    }
    std::string bytes;
    std::string name;
    if (const auto *path = std::get_if<std::filesystem::path>(&texture.source)) {
        auto read = utils::readFile(*path);
        if (!read) {
            return Err(std::move(read).unwrap_err());
        }
        bytes = std::move(read).unwrap();
        name = path->stem().string();
    } else if (const auto &image = std::get<ImportedTexture::EncodedImage>(texture.source)) {
        bytes.assign(image->begin(), image->end());
        name = "image";
    } else {
        return Err("the image of " + texture.describe() + " is null");
    }
    const auto *data = reinterpret_cast<const u8 *>(bytes.data());
    const u64 hash = render::textureImportHash(data, bytes.size(), texture.options);
    if (const auto found = textures_.find(hash); found != textures_.end()) {
        return Ok(MaterialTexture{found->second, texture.sampler});
    }
    const asset::AssetId id = part("textures", texture_leaves_.take(name, "image"));
    auto written = render::writeCookedTexture(
        file(id, render::cooked_texture_manifest_suffix), id.string(), render::TextureDimension::Texture2D,
        render::TextureStreaming::Auto, {}, hash, [&]() -> Result<render::TextureAssetData, std::string> {
            auto compiled = render::TextureCompiler().compileImage(data, bytes.size(), texture.options);
            if (!compiled) {
                return Err(texture.describe() + ": " + compiled.unwrap_err());
            }
            return compiled;
        });
    if (!written) {
        return Err(std::move(written).unwrap_err());
    }
    outputs_.push_back(written.unwrap().manifest);
    outputs_.push_back(written.unwrap().artifact);
    textures_.emplace(hash, id);
    return Ok(MaterialTexture{id, texture.sampler});
}

Result<asset::AssetId, std::string> CookWriter::material(const ImportedMaterial &material) {
    auto desc = resolveMaterial(material, [this](const ImportedTexture &image) { return texture(image); });
    if (!desc) {
        return Err(std::move(desc).unwrap_err());
    }
    auto recipe = render::material::litMaterialRecipe(desc.unwrap());
    if (!recipe) {
        return Err("material '" + material.name + "': " + recipe.unwrap_err());
    }
    auto base = asset::AssetService::load<render::material::Material>(recipe.unwrap().parent);
    if (!base) {
        return Err("material '" + material.name + "': " + base.unwrap_err());
    }
    if (auto checked = render::material::checkLitParent(desc.unwrap(), *base.unwrap()); !checked) {
        return Err("material '" + material.name + "': " + checked.unwrap_err());
    }
    if (auto merged = render::material::mergeParameters(base.unwrap()->parameters(), recipe.unwrap().overrides);
        !merged) {
        return Err("material '" + material.name + "': " + merged.unwrap_err());
    }
    const std::string leaf = material_leaves_.take(material.name, "material");
    asset::AssetId parent = recipe.unwrap().parent;
    if (const Option<render::material::OpacityMask> &mask = recipe.unwrap().mask) {
        // Instance leaves hold no '/', so masked ids never collide with them.
        parent = part("materials/masked", leaf);
        auto masked = base.unwrap()->masked(parent, *mask);
        if (!masked) {
            return Err("material '" + material.name + "': " + masked.unwrap_err());
        }
        if (auto written = writeJson(parent, material_suffix, masked.unwrap().json()); !written) {
            return Err(std::move(written).unwrap_err());
        }
    }
    const asset::AssetId id = part("materials", leaf);
    const render::material::MaterialInstanceDesc instance{id, parent, recipe.unwrap().overrides};
    if (auto written = writeJson(id, material_instance_suffix, instance.json()); !written) {
        return Err(std::move(written).unwrap_err());
    }
    return Ok(id);
}

Result<PrefabAsset, std::string> CookWriter::scene(const ImportedScene &scene, const asset::AssetId &id) {
    std::vector<asset::AssetId> material_ids;
    for (const ImportedMaterial &imported : scene.materials) {
        auto cooked = material(imported);
        if (!cooked) {
            return Err(std::move(cooked).unwrap_err());
        }
        material_ids.push_back(std::move(cooked).unwrap());
    }
    auto split = splitScene(scene, id, material_ids);
    if (!split) {
        return Err(std::move(split).unwrap_err());
    }
    ModelAssets &model = split.unwrap();
    for (const auto &[mesh_id, mesh] : model.meshes) {
        if (auto written = write(mesh_id, mesh); !written) {
            return Err(std::move(written).unwrap_err());
        }
    }
    for (const auto &[skeleton_id, skeleton] : model.skeletons) {
        if (auto written = write(skeleton_id, skeleton); !written) {
            return Err(std::move(written).unwrap_err());
        }
    }
    for (const auto &[animation_id, animation] : model.animations) {
        if (auto written = write(animation_id, animation); !written) {
            return Err(std::move(written).unwrap_err());
        }
    }
    return Ok(std::move(model.prefab));
}

Result<ModelManifest, std::string> ModelManifest::parse(const std::filesystem::path &manifest_path) {
    const auto fail = [&](const std::string &message) -> Result<ModelManifest, std::string> {
        return Err("invalid model manifest " + manifest_path.string() + ": " + message);
    };
    auto document = asset::readDocument(manifest_path);
    if (!document) {
        return fail(document.unwrap_err());
    }
    const nlohmann::json &json = document.unwrap();
    if (auto header =
            asset::checkDocument(json, "model", model_manifest_version, {"schema_version", "type", "id", "source"});
        !header) {
        return fail(header.unwrap_err());
    }
    auto id = asset::parseAssetId(json, "id");
    if (!id) {
        return fail(id.unwrap_err());
    }
    ModelManifest manifest;
    manifest.id = std::move(id).unwrap();
    const auto source = json.find("source");
    if (source == json.end() || !source->is_string() || source->get<std::string>().empty()) {
        return fail("source must be a model file relative to the manifest");
    }
    manifest.source = (manifest_path.parent_path() / source->get<std::string>()).lexically_normal();
    if (!std::filesystem::is_regular_file(manifest.source)) {
        return fail("source " + manifest.source.string() + " is not a file");
    }
    manifest.manifest_path = manifest_path;
    return Ok(std::move(manifest));
}

CookKind modelCookKind() {
    CookKind kind;
    kind.manifest_suffix = model_manifest_suffix;
    kind.type = "model";
    kind.parse = [](const std::filesystem::path &manifest_path) -> Result<CookJob, std::string> {
        auto manifest = ModelManifest::parse(manifest_path);
        if (!manifest) {
            return Err(std::move(manifest).unwrap_err());
        }
        CookJob job;
        job.id = manifest.unwrap().id;
        job.manifest_path = manifest_path;
        job.inputs = {manifest.unwrap().source.parent_path()};
        job.cook = [source = manifest.unwrap().source](CookWriter &writer) -> Result<Unit, std::string> {
            auto scene = importFile(source);
            if (!scene) {
                return Err(std::move(scene).unwrap_err());
            }
            auto prefab = writer.scene(scene.unwrap(), writer.id());
            if (!prefab) {
                return Err(std::move(prefab).unwrap_err());
            }
            return writer.write(writer.id(), prefab.unwrap());
        };
        return Ok(std::move(job));
    };
    return kind;
}

Result<CookSummary, std::string> cookAssets(const std::vector<std::filesystem::path> &source_roots,
                                            const std::filesystem::path &output_root,
                                            const std::vector<CookKind> &kinds) {
    auto jobs = scanManifests(source_roots, kinds);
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
            CookWriter writer(job.id, output_root, hash.unwrap());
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

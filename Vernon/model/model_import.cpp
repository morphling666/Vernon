#include "model/model_import.h"

#include "asset/asset_document.h"
#include "asset/asset_service.h"
#include "model/animation_document.h"
#include "model/mesh_document.h"
#include "model/model.h"
#include "model/prefab_cook.h"
#include "model/skeleton_document.h"
#include "render/material/asset/material_asset.h"
#include "render/material/asset/surface_material.h"
#include "render/texture/asset/texture_asset.h"
#include "render/texture/asset/texture_compiler.h"
#include "utils/file_io.h"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <map>
#include <system_error>

namespace vernon {
namespace {

using render::material::MaterialTexture;

constexpr std::string_view material_suffix = ".material.json";
constexpr std::string_view material_instance_suffix = ".material_instance.json";

/// The extension of an encoded image by its signature; none for a format the texture cook does not read.
Option<std::string> imageExtension(const std::string &bytes) {
    if (bytes.rfind("\x89PNG", 0) == 0) {
        return std::string(".png");
    }
    if (bytes.size() > 2 && static_cast<u8>(bytes[0]) == 0xFF && static_cast<u8>(bytes[1]) == 0xD8) {
        return std::string(".jpg");
    }
    if (bytes.rfind("BM", 0) == 0) {
        return std::string(".bmp");
    }
    return none;
}

} // namespace

Result<MaterialTexture, std::string> ImportWriter::texture(const ImportedTexture &texture) {
    if (const auto *id = std::get_if<asset::AssetId>(&texture.source)) {
        return Ok(MaterialTexture{*id, texture.sampler});
    }
    std::string data;
    std::string name = "image";
    Option<std::string> extension;
    if (const auto *path = std::get_if<std::filesystem::path>(&texture.source)) {
        auto read = utils::readFile(*path);
        if (!read) {
            return Err(std::move(read).unwrap_err());
        }
        data = std::move(read).unwrap();
        name = path->stem().string();
        if (render::textureImageSource(*path)) {
            std::string lower = path->extension().string();
            std::transform(lower.begin(), lower.end(), lower.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            extension = lower;
        }
    } else if (const auto &image = std::get<ImportedTexture::EncodedImage>(texture.source)) {
        data.assign(image->begin(), image->end());
        extension = imageExtension(data);
    } else {
        return Err("the image of " + texture.describe() + " is null");
    }
    if (!extension) {
        return Err(texture.describe() + " is an image of a format the texture cook does not read");
    }
    const u64 hash = render::textureImportHash(reinterpret_cast<const u8 *>(data.data()), data.size(), texture.options);
    if (const auto found = textures_.find(hash); found != textures_.end()) {
        return Ok(MaterialTexture{found->second, texture.sampler});
    }
    const std::string leaf = texture_leaves_.take(name, "image");
    const asset::AssetId id = part("textures", leaf);
    if (auto written = bytes(std::filesystem::path("textures") / (leaf + *extension), data); !written) {
        return Err(std::move(written).unwrap_err());
    }
    nlohmann::ordered_json manifest = {{"schema_version", 3},
                                       {"type", "texture"},
                                       {"id", id.string()},
                                       {"dimension", "2d"},
                                       {"usage", render::textureContentName(texture.options.content)},
                                       {"source", leaf + *extension}};
    if (texture.options.flip_y) {
        manifest["flip_y"] = true;
    }
    if (!texture.options.generate_mips) {
        manifest["mips"] = {{"generate", false}};
    }
    if (auto written = json(id, render::texture_manifest_suffix, manifest); !written) {
        return Err(std::move(written).unwrap_err());
    }
    textures_.emplace(hash, id);
    return Ok(MaterialTexture{id, texture.sampler});
}

Result<asset::AssetId, std::string> ImportWriter::material(const ImportedMaterial &material) {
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
    const std::string leaf = material_leaves_.take(material.name, "material");
    asset::AssetId parent = recipe.unwrap().parent;
    if (const Option<render::material::OpacityMask> &mask = recipe.unwrap().mask) {
        // Instance leaves hold no '/', so masked ids never collide with them.
        parent = part("materials/masked", leaf);
        auto masked = base.unwrap()->masked(parent, *mask);
        if (!masked) {
            return Err("material '" + material.name + "': " + masked.unwrap_err());
        }
        if (auto written = json(parent, material_suffix, masked.unwrap().json()); !written) {
            return Err(std::move(written).unwrap_err());
        }
    }
    const asset::AssetId id = part("materials", leaf);
    const render::material::MaterialInstanceDesc instance{id, parent, recipe.unwrap().overrides};
    if (auto written = json(id, material_instance_suffix, instance.json()); !written) {
        return Err(std::move(written).unwrap_err());
    }
    return Ok(id);
}

Result<Unit, std::string> ImportWriter::mesh(const asset::AssetId &id, MeshPart part, bool draw) {
    const std::map<u32, asset::AssetId> materials = std::move(part.materials);
    auto source = this->source(id, SourceMesh{std::move(part.mesh), std::move(part.skin)});
    if (!source) {
        return Err(std::move(source).unwrap_err());
    }
    // A slot is named by its name in the mesh when it has one, which survives edits that renumber slots.
    auto decoded = readSource<SourceMesh>(source.unwrap());
    if (!decoded) {
        return Err(std::move(decoded).unwrap_err());
    }
    const geometry::StringList &names = geometry::materialSlotNames(decoded.unwrap().mesh.attributes());
    MeshDocument document{id, source.unwrap().filename(), draw, {}, {}};
    for (const auto &[slot, material] : materials) {
        const bool named =
            slot < names.size() && !names[slot].empty() && std::count(names.begin(), names.end(), names[slot]) == 1;
        document.materials.emplace(named ? names[slot] : std::to_string(slot), material);
    }
    return json(id, mesh_document_suffix, document.json()).map([](const std::filesystem::path &) { return unit; });
}

Result<Unit, std::string> ImportWriter::skeleton(const asset::AssetId &id, const SkeletonAsset &skeleton) {
    return json(id, skeleton_document_suffix, SkeletonDocument{id, skeleton}.json())
        .map([](const std::filesystem::path &) { return unit; });
}

Result<Unit, std::string> ImportWriter::animation(const asset::AssetId &id, const AnimationAsset &animation) {
    auto source = this->source(id, SourceAnimation{animation.channels});
    if (!source) {
        return Err(std::move(source).unwrap_err());
    }
    const AnimationDocument document{id, animation.name, source.unwrap().filename()};
    return json(id, animation_document_suffix, document.json()).map([](const std::filesystem::path &) { return unit; });
}

namespace {

/// Every file `staging` holds, read back and cooked in memory as the build will, so import cannot write what the
/// cook rejects.
Result<Unit, std::string> validateStaged(const std::filesystem::path &staging,
                                         const std::vector<std::filesystem::path> &files) {
    const auto endsWith = [](const std::string &text, std::string_view suffix) {
        return text.size() >= suffix.size() && text.compare(text.size() - suffix.size(), suffix.size(), suffix) == 0;
    };
    for (const std::filesystem::path &relative : files) {
        const std::filesystem::path path = staging / relative;
        const std::string name = relative.generic_string();
        const auto document = [&]() { return asset::readDocument(path); };
        Result<Unit, std::string> checked = Ok(unit);
        if (endsWith(name, mesh_document_suffix)) {
            checked = document().and_then([&](const nlohmann::json &json) -> Result<Unit, std::string> {
                auto mesh = MeshDocument::parse(json);
                if (!mesh) {
                    return Err(std::move(mesh).unwrap_err());
                }
                auto source = readSource<SourceMesh>(path.parent_path() / mesh.unwrap().source);
                if (!source) {
                    return Err(std::move(source).unwrap_err());
                }
                if (!mesh.unwrap().draw) {
                    return Ok(unit);
                }
                return cookMesh(mesh.unwrap(), source.unwrap()).map([](const MeshAsset &) { return unit; });
            });
        } else if (endsWith(name, skeleton_document_suffix)) {
            checked = document().and_then([](const nlohmann::json &json) {
                return SkeletonDocument::parse(json).map([](const SkeletonDocument &) { return unit; });
            });
        } else if (endsWith(name, animation_document_suffix)) {
            checked = document().and_then([&](const nlohmann::json &json) -> Result<Unit, std::string> {
                auto animation = AnimationDocument::parse(json);
                if (!animation) {
                    return Err(std::move(animation).unwrap_err());
                }
                auto source = readSource<SourceAnimation>(path.parent_path() / animation.unwrap().source);
                if (!source) {
                    return Err(std::move(source).unwrap_err());
                }
                return cookAnimation(animation.unwrap(), source.unwrap()).map([](const AnimationAsset &) {
                    return unit;
                });
            });
        } else if (endsWith(name, prefab_manifest_suffix)) {
            checked = document().and_then([](const nlohmann::json &json) {
                return PrefabDocument::parse(json).map([](const PrefabDocument &) { return unit; });
            });
        } else if (endsWith(name, material_instance_suffix)) {
            checked = document().and_then([](const nlohmann::json &json) {
                return render::material::MaterialInstanceDesc::parse(json).map(
                    [](const render::material::MaterialInstanceDesc &) { return unit; });
            });
        } else if (endsWith(name, render::texture_manifest_suffix)) {
            auto descriptor = render::parseTextureManifest(path, staging);
            checked =
                descriptor
                    ? render::TextureCompiler{}.compile(descriptor.unwrap()).map([](const render::TextureAssetData &) {
                          return unit;
                      })
                    : Result<Unit, std::string>(Err(std::move(descriptor).unwrap_err()));
        }
        if (!checked) {
            return Err(name + ": " + checked.unwrap_err());
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> removeAll(const std::filesystem::path &path) {
    std::error_code error;
    std::filesystem::remove_all(path, error);
    if (error) {
        return Err("cannot remove " + path.string() + ": " + error.message());
    }
    return Ok(unit);
}

} // namespace

nlohmann::ordered_json ImportProvenance::json() const {
    return {{"source", source},
            {"content_hash", render::textureHashString(content_hash)},
            {"importer", importer},
            {"options", options}};
}

Result<ImportResult, std::string> importInto(const asset::AssetId &id, const std::filesystem::path &folder,
                                             bool replace,
                                             const std::function<Result<Unit, std::string>(ImportWriter &)> &write) {
    if (auto valid = id.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    const std::filesystem::path target = folder.lexically_normal();
    if (target.filename().empty()) {
        return Err("the import folder " + folder.string() + " names no folder");
    }
    if (std::filesystem::exists(target) && !replace) {
        return Err(target.string() + " exists; import into a new folder, or replace it and lose its edits");
    }
    // The staging folder sits beside the target, so the final rename stays on one file system.
    const std::filesystem::path staging = target.parent_path() / (target.filename().string() + ".importing");
    if (auto cleared = removeAll(staging); !cleared) {
        return Err(std::move(cleared).unwrap_err());
    }
    ImportWriter writer(id, staging);
    Result<Unit, std::string> written = write(writer);
    if (written) {
        written = validateStaged(staging, writer.files());
    }
    if (!written) {
        removeAll(staging);
        return Err(std::move(written).unwrap_err());
    }
    if (replace) {
        if (auto removed = removeAll(target); !removed) {
            removeAll(staging);
            return Err(std::move(removed).unwrap_err());
        }
    }
    std::error_code error;
    std::filesystem::rename(staging, target, error);
    if (error) {
        removeAll(staging);
        return Err("cannot move the import into " + target.string() + ": " + error.message());
    }
    return Ok(ImportResult{writer.files(), writer.warnings()});
}

Result<ImportResult, std::string> importScene(const ImportedScene &scene, const asset::AssetId &id,
                                              const std::filesystem::path &folder, const ImportProvenance &provenance,
                                              bool replace) {
    return importInto(id, folder, replace, [&](ImportWriter &writer) -> Result<Unit, std::string> {
        std::vector<asset::AssetId> material_ids;
        for (const ImportedMaterial &material : scene.materials) {
            auto written = writer.material(material);
            if (!written) {
                return Err(std::move(written).unwrap_err());
            }
            material_ids.push_back(written.unwrap());
        }
        auto split = splitSceneSources(scene, id, material_ids);
        if (!split) {
            return Err(std::move(split).unwrap_err());
        }
        ModelSources &model = split.unwrap();
        for (auto &[mesh_id, part] : model.meshes) {
            if (auto written = writer.mesh(mesh_id, std::move(part)); !written) {
                return written;
            }
        }
        for (const auto &[skeleton_id, skeleton] : model.skeletons) {
            if (auto written = writer.skeleton(skeleton_id, skeleton); !written) {
                return written;
            }
        }
        for (const auto &[animation_id, animation] : model.animations) {
            if (auto written = writer.animation(animation_id, animation); !written) {
                return written;
            }
        }
        auto prefab = prefabJson(id, model.prefab);
        if (!prefab) {
            return Err(std::move(prefab).unwrap_err());
        }
        prefab.unwrap()["import"] = provenance.json();
        return writer.json(id, prefab_manifest_suffix, prefab.unwrap()).map([](const std::filesystem::path &) {
            return unit;
        });
    });
}

} // namespace vernon

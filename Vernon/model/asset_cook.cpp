#include "model/asset_cook.h"

#include "asset/asset_document.h"
#include "model/animation_document.h"
#include "model/mesh_document.h"
#include "model/model_artifact.h"
#include "model/prefab_cook.h"
#include "model/skeleton_document.h"
#include "physics/physics_assets.h"
#include "render/material/asset/material_asset.h"
#include "utils/file_io.h"

namespace vernon {
namespace {

/// The document at `path`, parsed by `T::parse`, its errors naming the file.
template <typename T> Result<T, std::string> readAs(const std::filesystem::path &path) {
    auto document = asset::readDocument(path).and_then(T::parse);
    if (!document) {
        return Err("invalid document " + path.string() + ": " + document.unwrap_err());
    }
    return document;
}

} // namespace

CookKind meshCookKind() {
    CookKind kind;
    kind.manifest_suffix = mesh_document_suffix;
    kind.type = "mesh";
    kind.parse = [](const std::filesystem::path &path, const CookSources &) -> Result<CookJob, std::string> {
        auto document = readAs<MeshDocument>(path);
        if (!document) {
            return Err(std::move(document).unwrap_err());
        }
        const std::filesystem::path source = path.parent_path() / document.unwrap().source;
        CookJob job{document.unwrap().id, path, {source}, {}};
        job.cook = [document = document.unwrap(), source](CookWriter &writer) -> Result<Unit, std::string> {
            if (!document.draw) {
                return Ok(unit);
            }
            auto read = readSource<SourceMesh>(source);
            if (!read) {
                return Err(std::move(read).unwrap_err());
            }
            auto cooked = cookMesh(document, read.unwrap());
            if (!cooked) {
                return Err(std::move(cooked).unwrap_err());
            }
            return writer.write(document.id, cooked.unwrap());
        };
        return Ok(std::move(job));
    };
    return kind;
}

CookKind skeletonCookKind() {
    CookKind kind;
    kind.manifest_suffix = skeleton_document_suffix;
    kind.type = "skeleton";
    kind.parse = [](const std::filesystem::path &path, const CookSources &) -> Result<CookJob, std::string> {
        auto document = readAs<SkeletonDocument>(path);
        if (!document) {
            return Err(std::move(document).unwrap_err());
        }
        CookJob job{document.unwrap().id, path, {}, {}};
        job.cook = [document = document.unwrap()](CookWriter &writer) {
            return writer.write(document.id, document.skeleton);
        };
        return Ok(std::move(job));
    };
    return kind;
}

CookKind animationCookKind() {
    CookKind kind;
    kind.manifest_suffix = animation_document_suffix;
    kind.type = "animation";
    kind.parse = [](const std::filesystem::path &path, const CookSources &) -> Result<CookJob, std::string> {
        auto document = readAs<AnimationDocument>(path);
        if (!document) {
            return Err(std::move(document).unwrap_err());
        }
        const std::filesystem::path source = path.parent_path() / document.unwrap().source;
        CookJob job{document.unwrap().id, path, {source}, {}};
        job.cook = [document = document.unwrap(), source](CookWriter &writer) -> Result<Unit, std::string> {
            auto read = readSource<SourceAnimation>(source);
            if (!read) {
                return Err(std::move(read).unwrap_err());
            }
            auto cooked = cookAnimation(document, read.unwrap());
            if (!cooked) {
                return Err(std::move(cooked).unwrap_err());
            }
            return writer.write(document.id, cooked.unwrap());
        };
        return Ok(std::move(job));
    };
    return kind;
}

namespace {

/// A document cooked by validation: `parse` must accept it, and it is written as it is under its cooked name.
template <typename Parse>
CookKind documentCookKind(std::string_view suffix, std::string_view cooked_suffix, const std::string &type,
                          Parse parse) {
    CookKind kind;
    kind.manifest_suffix = suffix;
    kind.type = type + ".document";
    kind.outputs = {{cooked_suffix}};
    kind.parse = [parse, cooked_suffix](const std::filesystem::path &path,
                                        const CookSources &) -> Result<CookJob, std::string> {
        auto json = asset::readDocument(path);
        if (!json) {
            return Err(std::move(json).unwrap_err());
        }
        auto id = asset::parseAssetId(json.unwrap(), "id");
        if (!id) {
            return Err(path.string() + ": " + id.unwrap_err());
        }
        if (auto parsed = parse(json.unwrap()); !parsed) {
            return Err("invalid document " + path.string() + ": " + parsed.unwrap_err());
        }
        CookJob job{id.unwrap(), path, {}, {}};
        job.cook = [path, cooked_suffix, id = id.unwrap()](CookWriter &writer) -> Result<Unit, std::string> {
            // Written as authored, key order kept, so the cooked document reads like its source.
            auto text = utils::readFile(path);
            if (!text) {
                return Err(std::move(text).unwrap_err());
            }
            return writer.writeJson(id, cooked_suffix, nlohmann::ordered_json::parse(text.unwrap()));
        };
        return Ok(std::move(job));
    };
    return kind;
}

template <typename T> Result<Unit, std::string> accepted(Result<T, std::string> parsed) {
    return parsed ? Result<Unit, std::string>(Ok(unit))
                  : Result<Unit, std::string>(Err(std::move(parsed).unwrap_err()));
}

} // namespace

std::vector<CookKind> documentCookKinds() {
    return {
        documentCookKind(".material.json", ".material.cooked.json", "material",
                         [](const nlohmann::json &json) { return accepted(render::material::Material::parse(json)); }),
        documentCookKind(
            ".material_instance.json", ".material_instance.cooked.json", "material_instance",
            [](const nlohmann::json &json) { return accepted(render::material::MaterialInstanceDesc::parse(json)); }),
        documentCookKind(".physics_material.json", ".physics_material.cooked.json", "physics_material",
                         [](const nlohmann::json &json) { return accepted(physics::parsePhysicsMaterial(json)); }),
        documentCookKind(".motor.json", ".motor.cooked.json", "motor",
                         [](const nlohmann::json &json) { return accepted(physics::parseMotor(json)); })};
}

std::vector<CookKind> assetCookKinds() {
    return {meshCookKind(), skeletonCookKind(), animationCookKind(), prefabCookKind()};
}

} // namespace vernon

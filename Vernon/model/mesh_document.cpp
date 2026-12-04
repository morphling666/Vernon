#include "model/mesh_document.h"

#include "asset/asset_document.h"
#include "model/document_json.h"
#include "model/mesh_build.h"
#include "render/scene/geometry_table.h"

#include <algorithm>
#include <cctype>
#include <cmath>

namespace vernon {
namespace {

constexpr i64 mesh_document_version = 1;

bool decimal(const std::string &text) {
    return !text.empty() && text.size() < 10 &&
           std::all_of(text.begin(), text.end(), [](unsigned char c) { return std::isdigit(c) != 0; });
}

} // namespace

Result<MeshDocument, std::string> MeshDocument::parse(const nlohmann::json &json) {
    if (auto header = asset::checkDocument(json, "mesh", mesh_document_version,
                                           {"schema_version", "type", "id", "source", "draw", "materials", "build"});
        !header) {
        return Err(std::move(header).unwrap_err());
    }
    MeshDocument document;
    auto id = asset::parseAssetId(json, "id");
    if (!id) {
        return Err(std::move(id).unwrap_err());
    }
    document.id = id.unwrap();
    auto source = document::sourceUri(json, SourceType<SourceMesh>::extension);
    if (!source) {
        return Err(std::move(source).unwrap_err());
    }
    document.source = source.unwrap();
    if (const auto draw = json.find("draw"); draw != json.end()) {
        if (!draw->is_boolean()) {
            return Err(std::string("draw must be true or false"));
        }
        document.draw = draw->get<bool>();
    }
    if (const auto materials = json.find("materials"); materials != json.end()) {
        if (!materials->is_object()) {
            return Err(std::string("materials must map slots to material instance ids"));
        }
        for (const auto &[slot, material] : materials->items()) {
            auto material_id = asset::parseAssetId(*materials, slot);
            if (!material_id) {
                return Err("materials: " + material_id.unwrap_err());
            }
            document.materials.emplace(slot, material_id.unwrap());
        }
    }
    if (const auto build = json.find("build"); build != json.end()) {
        if (!build->is_object() || build->size() != build->count("crease_angle")) {
            return Err(std::string("build must be an object of crease_angle"));
        }
        if (const auto angle = build->find("crease_angle"); angle != build->end()) {
            if (!angle->is_number() || !(angle->get<f64>() >= 0.0 && angle->get<f64>() <= 180.0)) {
                return Err(std::string("build crease_angle must be degrees in [0, 180]"));
            }
            document.build.crease_angle = angle->get<f64>();
        }
    }
    return Ok(std::move(document));
}

nlohmann::ordered_json MeshDocument::json() const {
    nlohmann::ordered_json json = {{"schema_version", mesh_document_version},
                                   {"type", "mesh"},
                                   {"id", id.string()},
                                   {"source", source.generic_string()}};
    if (!draw) {
        json["draw"] = false;
    }
    if (!materials.empty()) {
        nlohmann::ordered_json slots = nlohmann::ordered_json::object();
        for (const auto &[slot, material] : materials) {
            slots[slot] = material.string();
        }
        json["materials"] = std::move(slots);
    }
    if (!(build == MeshBuildSettings{})) {
        json["build"] = {{"crease_angle", build.crease_angle}};
    }
    return json;
}

Result<MeshAsset, std::string> cookMesh(const MeshDocument &document, const SourceMesh &source) {
    if (!document.draw) {
        return Err("mesh " + document.id.string() + " is not drawn, so it has no cooked form");
    }
    const geometry::StringList &names = geometry::materialSlotNames(source.mesh.attributes());
    std::map<u32, asset::AssetId> materials;
    for (const auto &[slot, material] : document.materials) {
        const auto named = std::find(names.begin(), names.end(), slot);
        if (named == names.end() && !decimal(slot)) {
            return Err("materials name a slot '" + slot + "' the source does not have");
        }
        const u32 index =
            named != names.end() ? static_cast<u32>(named - names.begin()) : static_cast<u32>(std::stoul(slot));
        if (!materials.emplace(index, material).second) {
            return Err("materials name slot " + std::to_string(index) + " twice");
        }
    }
    const geometry::MeshOperatorRegistry operators =
        meshOperators(static_cast<f32>(document.build.crease_angle * EIGEN_PI / 180.0));
    auto desc = buildMesh(source.mesh, operators);
    if (!desc) {
        return Err(std::move(desc).unwrap_err());
    }
    auto geometry = render::makeGeometry(desc.unwrap());
    if (!geometry) {
        return Err(std::move(geometry).unwrap_err());
    }
    MeshAsset asset{std::move(geometry).unwrap(), std::move(materials), source.skin};
    if (auto valid = asset.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    return Ok(std::move(asset));
}

} // namespace vernon

#include "surface_material.h"

#include "asset/asset_service.h"
#include "render/material/asset/material_binding.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <utility>

namespace vernon::render::material {
namespace {

constexpr std::string_view lit_material = "materials/default_lit";
constexpr std::string_view lit_translucent_material = "materials/default_lit_translucent";
constexpr std::array<std::string_view, 6> foliage_materials{"materials/foliage_bark",    "materials/foliage_leaves",
                                                            "materials/grass",           "materials/ground_cover",
                                                            "materials/encounter_grass", "materials/meadow"};
constexpr std::string_view unlit_material = "materials/unlit";
constexpr std::string_view unlit_translucent_material = "materials/unlit_translucent";
constexpr std::string_view unlit_additive_material = "materials/unlit_additive";
constexpr std::string_view transient_material_prefix = "transient/material/";
constexpr std::string_view transient_instance_prefix = "transient/material_instance/";
constexpr std::string_view neutral_texture = "textures/white";

asset::AssetId contentId(std::string_view prefix, const std::string &content) {
    return asset::AssetId(std::string(prefix) + std::to_string(std::hash<std::string>{}(content)));
}

template <typename Vector> nlohmann::json array(const Vector &vector) {
    nlohmann::json values = nlohmann::json::array();
    for (Eigen::Index index = 0; index < vector.size(); ++index) {
        values.push_back(vector[index]);
    }
    return values;
}

Result<MaterialInstance, std::string> loadParent(std::string_view id) {
    const asset::AssetId parent_id{std::string(id)};
    auto parent = asset::AssetService::load<MaterialInstance>(parent_id);
    if (!parent) {
        return Err("surface material needs " + parent_id.string() + ": " + parent.unwrap_err());
    }
    return Ok(*parent.unwrap());
}

void overrideMap(nlohmann::json &overrides, const std::string &name, const Option<MaterialTexture> &map) {
    if (map) {
        overrides[name + "_map"] = map->texture.string();
        overrides[name + "_sampler"] = samplerJson(map->sampler);
    }
}

} // namespace

Result<MaterialInstance, std::string> deriveContent(const MaterialInstance &base, const nlohmann::json &overrides) {
    return MaterialInstance::derive(contentId(transient_instance_prefix, base.id().string() + overrides.dump()), base,
                                    overrides);
}

Result<LitMaterialRecipe, std::string> litMaterialRecipe(const LitMaterialDesc &desc) {
    if (desc.blend == MaterialBlend::Additive) {
        return Err("lit materials are opaque, masked or translucent");
    }
    LitMaterialRecipe recipe;
    recipe.parent =
        asset::AssetId(std::string(desc.blend == MaterialBlend::Translucent ? lit_translucent_material : lit_material));
    if (desc.parent) {
        const std::vector<asset::AssetId> parents = litMaterialParents();
        if (std::find(parents.begin(), parents.end(), *desc.parent) == parents.end()) {
            return Err(desc.parent->string() + " is not a material lit materials derive from");
        }
        recipe.parent = *desc.parent;
    }
    if (desc.blend == MaterialBlend::Masked) {
        // The mask samples the map alone, so the factor's alpha moves into the cutoff.
        const f32 alpha = std::max(desc.base_color.w(), std::numeric_limits<f32>::min());
        recipe.mask = OpacityMask{
            asset::AssetId(desc.base_color_map ? desc.base_color_map->texture.string() : std::string(neutral_texture)),
            3, std::clamp(desc.alpha_cutoff / alpha, 0.0F, 1.0F)};
    }
    recipe.overrides = {{"params",
                         {{"base_color", array(desc.base_color)},
                          {"emissive", array(desc.emissive)},
                          {"metallic", desc.metallic},
                          {"roughness", desc.roughness},
                          {"normal_scale", desc.normal_scale},
                          {"occlusion_strength", desc.occlusion_strength}}}};
    overrideMap(recipe.overrides, "base_color", desc.base_color_map);
    overrideMap(recipe.overrides, "metallic_roughness", desc.metallic_roughness_map);
    overrideMap(recipe.overrides, "normal", desc.normal_map);
    overrideMap(recipe.overrides, "occlusion", desc.occlusion_map);
    overrideMap(recipe.overrides, "emissive", desc.emissive_map);
    return Ok(std::move(recipe));
}

std::vector<asset::AssetId> litMaterialParents() {
    std::vector<asset::AssetId> parents{asset::AssetId(std::string(lit_material)),
                                        asset::AssetId(std::string(lit_translucent_material))};
    for (std::string_view id : foliage_materials) {
        parents.emplace_back(std::string(id));
    }
    return parents;
}

Result<Unit, std::string> checkLitParent(const LitMaterialDesc &desc, const Material &parent) {
    const MaterialBlend expected =
        desc.blend == MaterialBlend::Translucent ? MaterialBlend::Translucent : MaterialBlend::Opaque;
    if (parent.blend() != expected) {
        return Err(parent.id().string() + " is not " + (expected == MaterialBlend::Opaque ? "opaque" : "translucent") +
                   " as the material deriving from it");
    }
    return Ok(unit);
}

Result<MaterialInstance, std::string> makeLitMaterial(const LitMaterialDesc &desc) {
    auto recipe = litMaterialRecipe(desc);
    if (!recipe) {
        return Err(std::move(recipe).unwrap_err());
    }
    auto parent = loadParent(recipe.unwrap().parent.string());
    if (!parent) {
        return parent;
    }
    MaterialInstance base = std::move(parent).unwrap();
    if (auto checked = checkLitParent(desc, base.material()); !checked) {
        return Err(std::move(checked).unwrap_err());
    }
    if (const Option<OpacityMask> &mask = recipe.unwrap().mask) {
        const asset::AssetId id =
            contentId(transient_material_prefix,
                      base.id().string() + "/" + mask->texture.string() + "/" + std::to_string(mask->cutoff));
        auto masked = base.material().masked(id, *mask);
        if (!masked) {
            return Err(std::move(masked).unwrap_err());
        }
        base = MaterialInstance::of(
            asset::AssetHandle<Material>(id, std::make_shared<Material>(std::move(masked).unwrap())));
    }
    return deriveContent(base, recipe.unwrap().overrides);
}

Result<MaterialInstance, std::string> makeUnlitMaterial(const UnlitMaterialDesc &desc) {
    std::string_view parent_id;
    switch (desc.blend) {
    case MaterialBlend::Opaque:
        parent_id = unlit_material;
        break;
    case MaterialBlend::Translucent:
        parent_id = unlit_translucent_material;
        break;
    case MaterialBlend::Additive:
        parent_id = unlit_additive_material;
        break;
    case MaterialBlend::Masked:
        return Err("unlit materials are opaque, translucent or additive");
    }
    auto parent = loadParent(parent_id);
    if (!parent) {
        return parent;
    }
    nlohmann::json overrides = {{"params", {{"color", array(desc.color)}}}};
    overrideMap(overrides, "color", desc.color_map);
    return deriveContent(parent.unwrap(), overrides);
}

f32 blinnPhongRoughness(f32 exponent) {
    // A Blinn-Phong exponent n matches a microfacet alpha of sqrt(2 / (n + 2)) (Walter et al. 2007), and
    // alpha = roughness^2.
    return std::pow(2.0F / (std::max(exponent, 0.0F) + 2.0F), 0.25F);
}

LitMaterialDesc phongLitMaterial(const Eigen::Vector4f &diffuse, f32 exponent) {
    LitMaterialDesc desc;
    desc.base_color = diffuse;
    desc.metallic = 0.0F;
    desc.roughness = blinnPhongRoughness(exponent);
    desc.blend = diffuse.w() < 1.0F ? MaterialBlend::Translucent : MaterialBlend::Opaque;
    return desc;
}

} // namespace vernon::render::material

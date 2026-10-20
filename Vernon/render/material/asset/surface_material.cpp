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

Result<MaterialInstance, std::string> deriveContent(const MaterialInstance &base, const nlohmann::json &overrides) {
    return MaterialInstance::derive(contentId(transient_instance_prefix, base.id().string() + overrides.dump()), base,
                                    overrides);
}

} // namespace

Result<MaterialInstance, std::string> makeLitMaterial(const LitMaterialDesc &desc) {
    if (desc.blend == MaterialBlend::Additive) {
        return Err("lit materials are opaque, masked or translucent");
    }
    auto parent = loadParent(desc.blend == MaterialBlend::Translucent ? lit_translucent_material : lit_material);
    if (!parent) {
        return parent;
    }
    MaterialInstance base = std::move(parent).unwrap();
    if (desc.blend == MaterialBlend::Masked) {
        // The mask samples the map alone, so the factor's alpha moves into the cutoff.
        const f32 alpha = std::max(desc.base_color.w(), std::numeric_limits<f32>::min());
        OpacityMask mask{
            asset::AssetId(desc.base_color_map ? desc.base_color_map->texture.string() : std::string(neutral_texture)),
            3, std::clamp(desc.alpha_cutoff / alpha, 0.0F, 1.0F)};
        const asset::AssetId id =
            contentId(transient_material_prefix, mask.texture.string() + "/" + std::to_string(mask.cutoff));
        auto masked = base.material().masked(id, std::move(mask));
        if (!masked) {
            return Err(std::move(masked).unwrap_err());
        }
        base = MaterialInstance::of(
            asset::AssetHandle<Material>(id, std::make_shared<Material>(std::move(masked).unwrap())));
    }

    nlohmann::json overrides = {{"params",
                                 {{"base_color", array(desc.base_color)},
                                  {"emissive", array(desc.emissive)},
                                  {"metallic", desc.metallic},
                                  {"roughness", desc.roughness},
                                  {"normal_scale", desc.normal_scale},
                                  {"occlusion_strength", desc.occlusion_strength}}}};
    overrideMap(overrides, "base_color", desc.base_color_map);
    overrideMap(overrides, "metallic_roughness", desc.metallic_roughness_map);
    overrideMap(overrides, "normal", desc.normal_map);
    overrideMap(overrides, "occlusion", desc.occlusion_map);
    overrideMap(overrides, "emissive", desc.emissive_map);
    return deriveContent(base, overrides);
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

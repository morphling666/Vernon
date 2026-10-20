#include "material_asset.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <utility>

namespace vernon::render::material {
namespace {

constexpr u32 material_schema_version = 1;

template <typename Enum, usize Size>
Result<Enum, std::string> parseName(const nlohmann::json &json, const char *key,
                                    const std::array<std::pair<std::string_view, Enum>, Size> &names) {
    const auto found = json.find(key);
    if (found != json.end() && found->is_string()) {
        const std::string &value = found->get_ref<const std::string &>();
        for (const auto &[name, item] : names) {
            if (name == value) {
                return Ok(item);
            }
        }
    }
    std::string message = std::string(key) + " must be one of";
    for (const auto &[name, item] : names) {
        message += " '" + std::string(name) + "'";
    }
    return Err(std::move(message));
}

Result<asset::AssetId, std::string> parseAssetId(const nlohmann::json &json, const char *key) {
    const auto found = json.find(key);
    if (found == json.end() || !found->is_string()) {
        return Err(std::string(key) + " must be an asset id");
    }
    asset::AssetId id(found->get<std::string>());
    auto valid = id.validate();
    if (!valid) {
        return Err(std::string(key) + " must be an asset id: " + valid.unwrap_err());
    }
    return Ok(std::move(id));
}

Result<Unit, std::string> checkHeader(const nlohmann::json &json, std::string_view type,
                                      std::initializer_list<std::string_view> keys) {
    if (!json.is_object()) {
        return Err(std::string(type) + " must be a JSON object");
    }
    for (const auto &[key, value] : json.items()) {
        if (std::find(keys.begin(), keys.end(), key) == keys.end()) {
            return Err("unknown " + std::string(type) + " key '" + key + "'");
        }
    }
    const auto version = json.find("schema_version");
    if (version == json.end() || !version->is_number_integer() || version->get<i64>() != material_schema_version) {
        return Err("schema_version must be " + std::to_string(material_schema_version));
    }
    const auto found_type = json.find("type");
    if (found_type == json.end() || !found_type->is_string() || found_type->get<std::string>() != type) {
        return Err("type must be '" + std::string(type) + "'");
    }
    return Ok(unit);
}

Result<nlohmann::json, std::string> parseParameters(const nlohmann::json &json) {
    const auto found = json.find("parameters");
    if (found == json.end() || !found->is_object()) {
        return Err("parameters must be an object");
    }
    return Ok(*found);
}

Result<OpacityMask, std::string> parseOpacityMask(const nlohmann::json &json) {
    if (!json.is_object()) {
        return Err("masked needs opacity_mask");
    }
    for (const auto &[key, value] : json.items()) {
        if (key != "texture" && key != "channel" && key != "cutoff") {
            return Err("unknown opacity_mask key '" + key + "'");
        }
    }
    auto texture = parseAssetId(json, "texture");
    if (!texture) {
        return Err("opacity_mask." + texture.unwrap_err());
    }
    auto channel = parseName<u8>(
        json, "channel", std::array<std::pair<std::string_view, u8>, 4>{{{"r", 0}, {"g", 1}, {"b", 2}, {"a", 3}}});
    if (!channel) {
        return Err("opacity_mask." + channel.unwrap_err());
    }
    const auto cutoff = json.find("cutoff");
    if (cutoff == json.end() || !cutoff->is_number() || cutoff->get<f64>() < 0.0 || cutoff->get<f64>() > 1.0) {
        return Err("opacity_mask.cutoff must be a number in [0, 1]");
    }
    return Ok(OpacityMask{std::move(texture).unwrap(), channel.unwrap(), cutoff->get<f32>()});
}

Result<Unit, std::string> mergeInto(nlohmann::json &target, const nlohmann::json &overrides,
                                    const std::string &prefix) {
    for (const auto &[key, value] : overrides.items()) {
        const std::string path = prefix + key;
        const auto found = target.find(key);
        if (found == target.end()) {
            return Err("override '" + path + "' names no parameter of its parent");
        }
        if (found->is_object() != value.is_object()) {
            return Err("override '" + path + "' must keep the parent's shape");
        }
        if (value.is_object()) {
            auto nested = mergeInto(*found, value, path + ".");
            if (!nested) {
                return nested;
            }
        } else {
            *found = value;
        }
    }
    return Ok(unit);
}

bool identifier(std::string_view text) {
    if (text.empty() || std::isdigit(static_cast<unsigned char>(text.front())) != 0) {
        return false;
    }
    return std::all_of(text.begin(), text.end(), [](char letter) {
        return std::isalnum(static_cast<unsigned char>(letter)) != 0 || letter == '_';
    });
}

} // namespace

std::string_view contextName(MaterialContext context) {
    switch (context) {
    case MaterialContext::Depth:
        return "depth";
    case MaterialContext::MaskedDepth:
        return "masked_depth";
    case MaterialContext::Forward:
        return "forward";
    case MaterialContext::Translucent:
        return "translucent";
    case MaterialContext::Additive:
        return "additive";
    }
    return {};
}

bool contextReadsSurface(MaterialContext context) {
    return context != MaterialContext::Depth && context != MaterialContext::MaskedDepth;
}

std::vector<MaterialContext> requiredContexts(MaterialBlend blend) {
    switch (blend) {
    case MaterialBlend::Opaque:
        return {MaterialContext::Depth, MaterialContext::Forward};
    case MaterialBlend::Masked:
        return {MaterialContext::MaskedDepth, MaterialContext::Forward};
    case MaterialBlend::Translucent:
        return {MaterialContext::Translucent};
    case MaterialBlend::Additive:
        return {MaterialContext::Additive};
    }
    return {};
}

asset::AssetId materialProgramId(MaterialContext context, std::string_view surface) {
    std::string id = std::string(material_program_root) + "/" + std::string(contextName(context));
    if (contextReadsSurface(context)) {
        std::string path(surface);
        std::replace(path.begin(), path.end(), '.', '/');
        std::replace(path.begin(), path.end(), ':', '/');
        id += "/" + path;
    }
    return asset::AssetId(std::move(id));
}

bool validTypeIdentity(std::string_view identity) {
    const usize colon = identity.find(':');
    if (colon == std::string_view::npos || !identifier(identity.substr(colon + 1))) {
        return false;
    }
    std::string_view module = identity.substr(0, colon);
    while (true) {
        const usize dot = module.find('.');
        if (!identifier(module.substr(0, dot))) {
            return false;
        }
        if (dot == std::string_view::npos) {
            return true;
        }
        module.remove_prefix(dot + 1);
    }
}

Result<Material, std::string> Material::parse(const nlohmann::json &json) {
    auto header = checkHeader(
        json, "material", {"schema_version", "type", "id", "domain", "blend", "surface", "parameters", "opacity_mask"});
    if (!header) {
        return Err(std::move(header).unwrap_err());
    }
    Material material;
    auto id = parseAssetId(json, "id");
    if (!id) {
        return Err(std::move(id).unwrap_err());
    }
    material.id_ = std::move(id).unwrap();
    auto domain = parseName<MaterialDomain>(json, "domain",
                                            std::array<std::pair<std::string_view, MaterialDomain>, 4>{{
                                                {"surface", MaterialDomain::Surface},
                                                {"decal", MaterialDomain::Decal},
                                                {"post_process", MaterialDomain::PostProcess},
                                                {"ui", MaterialDomain::Ui},
                                            }});
    if (!domain) {
        return Err(std::move(domain).unwrap_err());
    }
    material.domain_ = domain.unwrap();
    if (material.domain_ != MaterialDomain::Surface) {
        return Err("domain '" + json.at("domain").get<std::string>() + "' has no material contexts yet");
    }
    auto blend = parseName<MaterialBlend>(json, "blend",
                                          std::array<std::pair<std::string_view, MaterialBlend>, 4>{{
                                              {"opaque", MaterialBlend::Opaque},
                                              {"masked", MaterialBlend::Masked},
                                              {"translucent", MaterialBlend::Translucent},
                                              {"additive", MaterialBlend::Additive},
                                          }});
    if (!blend) {
        return Err(std::move(blend).unwrap_err());
    }
    material.blend_ = blend.unwrap();
    const auto surface = json.find("surface");
    if (surface == json.end() || !surface->is_string() || !validTypeIdentity(surface->get<std::string>())) {
        return Err("surface must be a type identity '<module>:<Class>'");
    }
    material.surface_ = surface->get<std::string>();
    auto parameters = parseParameters(json);
    if (!parameters) {
        return Err(std::move(parameters).unwrap_err());
    }
    material.parameters_ = std::move(parameters).unwrap();
    const auto mask = json.find("opacity_mask");
    if (material.blend_ == MaterialBlend::Masked) {
        auto parsed = parseOpacityMask(mask != json.end() ? *mask : nlohmann::json());
        if (!parsed) {
            return Err(std::move(parsed).unwrap_err());
        }
        material.opacity_mask_ = std::move(parsed).unwrap();
    } else if (mask != json.end()) {
        return Err("only masked materials have opacity_mask");
    }
    return Ok(std::move(material));
}

Result<Material, std::string> Material::masked(asset::AssetId id, OpacityMask mask) const {
    if (blend_ != MaterialBlend::Opaque) {
        return Err("material " + id_.string() + " is not opaque, so it has no masked variant");
    }
    for (const asset::AssetId *checked : {&id, &mask.texture}) {
        auto valid = checked->validate();
        if (!valid) {
            return Err(std::move(valid).unwrap_err());
        }
    }
    if (mask.channel > 3 || !(mask.cutoff >= 0.0F && mask.cutoff <= 1.0F)) {
        return Err("opacity mask needs a channel in [0, 3] and a cutoff in [0, 1]");
    }
    Material material = *this;
    material.id_ = std::move(id);
    material.blend_ = MaterialBlend::Masked;
    material.opacity_mask_ = std::move(mask);
    return Ok(std::move(material));
}

Result<MaterialInstanceDesc, std::string> MaterialInstanceDesc::parse(const nlohmann::json &json) {
    auto header = checkHeader(json, "material_instance", {"schema_version", "type", "id", "parent", "parameters"});
    if (!header) {
        return Err(std::move(header).unwrap_err());
    }
    auto id = parseAssetId(json, "id");
    if (!id) {
        return Err(std::move(id).unwrap_err());
    }
    auto parent = parseAssetId(json, "parent");
    if (!parent) {
        return Err(std::move(parent).unwrap_err());
    }
    auto parameters = parseParameters(json);
    if (!parameters) {
        return Err(std::move(parameters).unwrap_err());
    }
    return Ok(MaterialInstanceDesc{std::move(id).unwrap(), std::move(parent).unwrap(), std::move(parameters).unwrap()});
}

MaterialInstance MaterialInstance::of(asset::AssetHandle<Material> material) {
    MaterialInstance instance;
    instance.id_ = material.id();
    instance.parameters_ = material->parameters();
    instance.material_ = std::move(material);
    return instance;
}

Result<MaterialInstance, std::string> MaterialInstance::derive(asset::AssetId id, const MaterialInstance &parent,
                                                               const nlohmann::json &overrides) {
    auto merged = mergeParameters(parent.parameters_, overrides);
    if (!merged) {
        return Err("material instance " + id.string() + ": " + merged.unwrap_err());
    }
    MaterialInstance instance;
    instance.id_ = std::move(id);
    instance.material_ = parent.material_;
    instance.parameters_ = std::move(merged).unwrap();
    return Ok(std::move(instance));
}

Result<nlohmann::json, std::string> mergeParameters(const nlohmann::json &base, const nlohmann::json &overrides) {
    if (!base.is_object() || !overrides.is_object()) {
        return Err("parameters must be an object");
    }
    nlohmann::json merged = base;
    auto merged_ok = mergeInto(merged, overrides, "");
    if (!merged_ok) {
        return Err(std::move(merged_ok).unwrap_err());
    }
    return Ok(std::move(merged));
}

} // namespace vernon::render::material

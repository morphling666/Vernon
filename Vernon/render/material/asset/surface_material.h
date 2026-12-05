#ifndef VERNON_RENDER_SURFACE_MATERIAL_H
#define VERNON_RENDER_SURFACE_MATERIAL_H

#include "render/material/asset/material_asset.h"
#include "render/texture/texture_storage.h"

#include <Eigen/Core>

#include <string>

namespace vernon::render::material {

struct MaterialTexture {
    asset::AssetId texture;
    SamplerDescriptor2D sampler;
};

/// A glTF 2.0 metallic-roughness material. Factors multiply their maps, so an absent map is a neutral one.
struct LitMaterialDesc {
    Eigen::Vector4f base_color{Eigen::Vector4f::Ones()};
    Eigen::Vector3f emissive{Eigen::Vector3f::Zero()};
    f32 metallic{1.0F};
    f32 roughness{1.0F};
    f32 normal_scale{1.0F};
    f32 occlusion_strength{1.0F};
    Option<MaterialTexture> base_color_map;
    // Roughness in green, metallic in blue.
    Option<MaterialTexture> metallic_roughness_map;
    Option<MaterialTexture> normal_map;
    // Occlusion in red.
    Option<MaterialTexture> occlusion_map;
    Option<MaterialTexture> emissive_map;
    /// Opaque, Masked or Translucent. Masked cuts where the base color's alpha falls below `alpha_cutoff`.
    MaterialBlend blend{MaterialBlend::Opaque};
    f32 alpha_cutoff{0.5F};
    /// One of `litMaterialParents()` to derive from instead of the built-in lit material of `blend`, such as a foliage
    /// material for a plant; its blend must be `blend`'s, opaque for a masked one.
    Option<asset::AssetId> parent;
};

/// A surface that shows its color without lighting; the factor multiplies the map.
struct UnlitMaterialDesc {
    Eigen::Vector4f color{Eigen::Vector4f::Ones()};
    Option<MaterialTexture> color_map;
    /// Opaque, Translucent or Additive.
    MaterialBlend blend{MaterialBlend::Opaque};
};

/// How a lit material derives from the built-in lit materials, as an import builds it in memory and a cook writes it.
struct LitMaterialRecipe {
    /// The description's parent, else `materials/default_lit`, or `materials/default_lit_translucent` when
    /// translucent.
    asset::AssetId parent;
    /// Present for a masked material, which is the opaque parent cut by it.
    Option<OpacityMask> mask;
    /// The instance's overrides of the parent's (or the masked material's) parameters.
    nlohmann::json overrides;
};

Result<LitMaterialRecipe, std::string> litMaterialRecipe(const LitMaterialDesc &desc);
/// `base` with `overrides` merged over its parameters, as an instance whose id follows from `base`'s and the overrides,
/// so equal derivations give equal ids.
Result<MaterialInstance, std::string> deriveContent(const MaterialInstance &base, const nlohmann::json &overrides);
/// The built-in materials a `LitMaterialRecipe` may derive from: those with DefaultLitSurface's parameters. Cooks hash
/// them, since masked materials copy their parent.
std::vector<asset::AssetId> litMaterialParents();
/// Whether `parent`, the material a recipe of `desc` loaded, has the blend `desc` derives from it.
Result<Unit, std::string> checkLitParent(const LitMaterialDesc &desc, const Material &parent);
/// The recipe of `desc` as an instance. Ids follow from the content, so equal descriptions give instances with equal
/// ids.
Result<MaterialInstance, std::string> makeLitMaterial(const LitMaterialDesc &desc);
/// Derives the description from `materials/unlit` or its translucent or additive sibling, with ids as
/// `makeLitMaterial`'s.
Result<MaterialInstance, std::string> makeUnlitMaterial(const UnlitMaterialDesc &desc);

/// The roughness whose microfacet lobe matches a Blinn-Phong specular exponent, for importing Phong materials.
f32 blinnPhongRoughness(f32 exponent);
/// A dielectric for a Phong material's diffuse color, with its opacity in alpha; translucent unless opaque.
LitMaterialDesc phongLitMaterial(const Eigen::Vector4f &diffuse = Eigen::Vector4f::Ones(), f32 exponent = 32.0F);

} // namespace vernon::render::material

#endif

#ifndef VERNON_RENDER_MATERIAL_BINDING_H
#define VERNON_RENDER_MATERIAL_BINDING_H

#include "program/core/program_binding.h"
#include "render/material/asset/material_asset.h"
#include "render/texture/sampler_cache.h"

#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace vernon::render::material {

/// Prefix of the boundary slots the context templates give the surface binding group.
inline constexpr std::string_view material_slot_prefix = "material.";

/// The material sampler object that parses back to `sampler`.
nlohmann::json samplerJson(const SamplerDescriptor2D &sampler);

/// The key of a material Program's variant for `geometry`, such as `static_mesh_geometry`, and for `surface` in the
/// contexts that read it; null for those that do not.
Result<program::ProgramVariant, std::string> materialProgramVariant(const GeometryIdentity &geometry,
                                                                    const std::string *surface);

/// Loads the material Program of `context` and selects the variant for `geometry`.
Result<std::shared_ptr<program::ProgramExecutable>, std::string>
resolveMaterialProgram(MaterialContext context, const Material &material, const GeometryIdentity &geometry);

/// Material parameters checked against one Program's `material.*` slots: Struct and scalar fields as bytes in their
/// reflected value layout, textures as asset ids, samplers as descriptors. Only for contexts that read the surface.
class MaterialBindings {
public:
    struct Value {
        std::string parameter;
        std::vector<u8> bytes;
    };
    struct Image {
        std::string parameter;
        asset::AssetId texture;
        /// The slot's reflected dimension, which decides the texture class the asset loads as.
        VernonTextureDimension dimension{VERNON_TEXTURE_2D};
    };
    struct Sampler {
        std::string parameter;
        SamplerDescriptor2D descriptor;
    };

    /// Every `material.*` slot needs a parameter and every parameter a slot, so a material and the surface type it
    /// names cannot drift apart unnoticed.
    static Result<MaterialBindings, std::string> compile(const program::ProgramExecutable &program,
                                                         const nlohmann::json &parameters);

    const std::vector<Value> &values() const { return values_; }
    const std::vector<Image> &images() const { return images_; }
    const std::vector<Sampler> &samplers() const { return samplers_; }

private:
    std::vector<Value> values_;
    std::vector<Image> images_;
    std::vector<Sampler> samplers_;
};

class MaterialResourceResolver {
public:
    virtual Result<program::ProgramImageBinding, std::string> image(const asset::AssetId &texture,
                                                                    VernonTextureDimension dimension) = 0;
    virtual Result<program::ProgramSamplerBinding, std::string> sampler(const SamplerDescriptor2D &descriptor) = 0;
    virtual ~MaterialResourceResolver() = default;
};

/// Resolves textures through `AssetService` and shares samplers through a `SamplerCache` on `device`.
class AssetMaterialResourceResolver final : public MaterialResourceResolver {
public:
    explicit AssetMaterialResourceResolver(VernonRhiDevice device) : samplers_(device) {}

    /// Material textures are 2D textures or 2D texture arrays.
    Result<program::ProgramImageBinding, std::string> image(const asset::AssetId &texture,
                                                            VernonTextureDimension dimension) override;
    Result<program::ProgramSamplerBinding, std::string> sampler(const SamplerDescriptor2D &descriptor) override;

private:
    SamplerCache samplers_;
};

Result<Unit, std::string> bindMaterial(program::ProgramBindingSet &bindings, const MaterialBindings &material,
                                       MaterialResourceResolver &resources);

} // namespace vernon::render::material

#endif

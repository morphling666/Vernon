#ifndef VERNON_RENDER_MATERIAL_ASSET_H
#define VERNON_RENDER_MATERIAL_ASSET_H

#include "asset/asset_handle.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <nlohmann/json.hpp>

#include <string>
#include <string_view>
#include <vector>

namespace vernon::render::material {

enum class MaterialDomain : u8 { Surface, Decal, PostProcess, Ui };
enum class MaterialBlend : u8 { Opaque, Masked, Translucent, Additive };

/// A pass-facing Program family of the shader library (`contexts.py`), whose material Programs are keyed by the
/// surface type: every one runs the surface's `vertex()`.
enum class MaterialContext : u8 { Depth, MaskedDepth, Shadow, MaskedShadow, Forward, Translucent, Additive };

inline constexpr std::string_view material_program_root = "programs/materials";

/// The type identities of a geometry kind (`render::GeometryKind`): its vertex group, the GEOMETRY of every context,
/// and its surface data group, the GEOMETRY_DATA of the contexts that read the surface.
struct GeometryIdentity {
    std::string_view geometry;
    std::string_view surface_data;
};

std::string_view contextName(MaterialContext context);
/// Contexts a blend mode draws in, depth first.
std::vector<MaterialContext> requiredContexts(MaterialBlend blend);
/// The context's Program for `surface`; must match `bundle_id` in `engine/assets/materials.py`.
asset::AssetId materialProgramId(MaterialContext context, std::string_view surface);
/// The geometry-only Program of the depth or shadow pass, which geometry kinds without a material draw with; must
/// match `bundle_id(context, None)` in `engine/assets/materials.py`.
asset::AssetId passProgramId(MaterialContext context);
bool validTypeIdentity(std::string_view identity);

struct OpacityMask {
    asset::AssetId texture;
    u8 channel{3};
    f32 cutoff{0.5F};
};

/// A `*.material.json` asset. Parameters stay JSON because the cooked Program reflection, not the asset, is their
/// schema; they are checked when compiled against a Program.
class Material {
public:
    static Result<Material, std::string> parse(const nlohmann::json &json);
    /// This opaque material cut by `mask`, for masks that differ per use and so cannot be a material asset.
    Result<Material, std::string> masked(asset::AssetId id, OpacityMask mask) const;
    /// The `*.material.json` that parses into this material.
    nlohmann::ordered_json json() const;

    const asset::AssetId &id() const { return id_; }
    MaterialDomain domain() const { return domain_; }
    MaterialBlend blend() const { return blend_; }
    const std::string &surface() const { return surface_; }
    const Option<OpacityMask> &opacityMask() const { return opacity_mask_; }
    /// World meters the surface's vertex function may move a vertex at most, which culling bounds grow by; 0 for a
    /// surface without one.
    f64 maxVertexOffset() const { return max_vertex_offset_; }
    const nlohmann::json &parameters() const { return parameters_; }

private:
    asset::AssetId id_;
    MaterialDomain domain_{MaterialDomain::Surface};
    MaterialBlend blend_{MaterialBlend::Opaque};
    std::string surface_;
    Option<OpacityMask> opacity_mask_;
    f64 max_vertex_offset_{0.0};
    nlohmann::json parameters_ = nlohmann::json::object();
};

/// The parsed `*.material_instance.json` file before its parent chain is resolved.
struct MaterialInstanceDesc {
    asset::AssetId id;
    asset::AssetId parent;
    nlohmann::json parameters = nlohmann::json::object();

    static Result<MaterialInstanceDesc, std::string> parse(const nlohmann::json &json);
    /// The `*.material_instance.json` that parses into this description.
    nlohmann::ordered_json json() const;
};

/// A material with the overrides of an instance chain applied. Instances never change the blend, surface or opacity
/// mask, so they share the material's Programs.
class MaterialInstance {
public:
    /// The instance a material denotes without overrides.
    static MaterialInstance of(asset::AssetHandle<Material> material);
    static Result<MaterialInstance, std::string> derive(asset::AssetId id, const MaterialInstance &parent,
                                                        const nlohmann::json &overrides);

    const asset::AssetId &id() const { return id_; }
    const Material &material() const { return *material_; }
    const asset::AssetHandle<Material> &materialHandle() const { return material_; }
    const nlohmann::json &parameters() const { return parameters_; }

private:
    asset::AssetId id_;
    asset::AssetHandle<Material> material_;
    nlohmann::json parameters_ = nlohmann::json::object();
};

/// Replaces leaves of `base` with those of `overrides`, recursing into objects. Every override key must exist in
/// `base`, so a typo cannot silently add a parameter the Program never reads.
Result<nlohmann::json, std::string> mergeParameters(const nlohmann::json &base, const nlohmann::json &overrides);

} // namespace vernon::render::material

#endif

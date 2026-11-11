#include "render/frame/scene_passes.h"

#include "asset/asset_service.h"
#include "backends/device_buffer.h"
#include "backends/runtime.h"
#include "program/core/program_asset.h"
#include "program/core/program_invocation.h"
#include "program/core/program_schedule.h"
#include "render/frame/cull_tree.h"
#include "render/frame/frame_values.h"
#include "render/frame/geometry_kind_passes.h"
#include "render/frame/instance_table.h"
#include "render/frame/mesh_geometry_passes.h"
#include "render/material/asset/material_binding.h"
#include "render/scene/mesh_geometry.h"
#include "render/texture/texture_binding.h"
#include "utils/common.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <map>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace vernon::render {
namespace {

enum class ScenePass : u8 { Shadow, Depth, Forward, Translucent };
constexpr usize scene_pass_count = 4;
constexpr std::array<const char *, scene_pass_count> pass_labels{"shadow", "depth", "forward", "translucent"};

constexpr usize index(ScenePass pass) { return static_cast<usize>(pass); }

// The depth and shadow passes' own Programs, which geometry kinds without a material draw with.
constexpr const char *shadow_bundle = "programs/materials/shadow";
constexpr const char *depth_bundle = "programs/materials/depth";
// The color passes' own variants and placeholder materials: the surface and blend of each instance fix its pass's
// Program and `material.*` reflection, so they must be library materials that always exist.
constexpr const char *forward_material = "materials/default_lit";
constexpr const char *translucent_material = "materials/unlit_translucent";

constexpr const char *instance_group = "instances.";
constexpr const char *material_group = "material.";
constexpr const char *cascade_group = "cascade.";
constexpr const char *cascade_constants = "cascade.constants";
constexpr const char *mask_constants = "opacity_mask.constants";
// surface.py's TIME_PERIOD and SPACE_PERIOD: the view's clock and camera wrap so the stage contexts keep them precise
// in f32.
constexpr f64 time_period = 4096.0;
constexpr f64 space_period = 1024.0;

/// `value` in [0, period), computed in f64 so the f32 the frame packs is exact to the period's precision.
f64 wrapPeriod(f64 value, f64 period) { return value - (period * std::floor(value / period)); }

/// The pass a blend's sections shade in and the context whose Program they draw with.
struct ColorPass {
    ScenePass pass{};
    material::MaterialContext context{};
};

ColorPass colorPass(material::MaterialBlend blend) {
    switch (blend) {
    case material::MaterialBlend::Opaque:
    case material::MaterialBlend::Masked:
        break;
    case material::MaterialBlend::Translucent:
        return {ScenePass::Translucent, material::MaterialContext::Translucent};
    case material::MaterialBlend::Additive:
        return {ScenePass::Translucent, material::MaterialContext::Additive};
    }
    return {ScenePass::Forward, material::MaterialContext::Forward};
}

std::string colorBundle(const material::Material &material) {
    return material::materialProgramId(colorPass(material.blend()).context, material.surface()).string();
}

/// Whether the blend draws in the depth and shadow passes.
bool castsDepth(material::MaterialBlend blend) { return colorPass(blend).pass == ScenePass::Forward; }

/// The Program a material that casts depth draws with in the depth or shadow `pass`.
std::string rasterBundle(const material::Material &material, ScenePass pass) {
    using material::MaterialContext;
    const bool masked = material.blend() == material::MaterialBlend::Masked;
    const MaterialContext context = pass == ScenePass::Shadow
                                        ? (masked ? MaterialContext::MaskedShadow : MaterialContext::Shadow)
                                        : (masked ? MaterialContext::MaskedDepth : MaterialContext::Depth);
    return material::materialProgramId(context, material.surface()).string();
}

// contexts.py's `Instances`: origin high, origin low and the rows of rotation-scale, now and at the previous frame;
// the object ID, and whether the instance receives shadows and moved since the previous frame.
constexpr u32 instance_placement_texels = 5;
constexpr u32 instance_float_texels = 2 * instance_placement_texels;
constexpr u32 instance_uint_texels = 2;
// What decides a proxy's batches rather than only its row.
constexpr ProxyFlags batch_flags = ProxyFlags::Visible | ProxyFlags::CastShadow;
// The cull classes of proxies batched as visible, and of those of them that cast shadows.
constexpr u8 cull_drawn = 1;
constexpr u8 cull_casts = 2;

void packPlacement(const InstancePlacement &placement, f32 *texels) {
    const Eigen::Matrix3f &linear = placement.linear;
    const auto [high, low] = splitHighLow(placement.translation);
    for (usize axis = 0; axis < 3; ++axis) {
        texels[axis] = static_cast<f32>(high[axis]);
        texels[4 + axis] = static_cast<f32>(low[axis]);
        for (usize column = 0; column < 3; ++column) {
            texels[8 + (axis * 4) + column] =
                linear(static_cast<Eigen::Index>(axis), static_cast<Eigen::Index>(column));
        }
    }
}

void writeInstance(InstanceTable &table, u32 row, const RenderProxy &proxy, u32 instance) {
    const ProxyTransform instance_transform = proxy.instanceTransform(instance);
    std::array<f32, instance_float_texels * 4> floats{};
    packPlacement(placeInstance(proxy.transform, instance_transform), floats.data());
    packPlacement(placeInstance(proxy.previous_transform, instance_transform),
                  floats.data() + (instance_placement_texels * 4));
    const bool moved = proxy.previous_transform != proxy.transform;
    const std::array<u32, instance_uint_texels> uints{
        (hasFlags(proxy.flags, ProxyFlags::Selectable) ? proxy.pick_ids[instance] + 1 : 0) |
            (hasFlags(proxy.flags, ProxyFlags::Selected) ? selected_object_bit : 0),
        (hasFlags(proxy.flags, ProxyFlags::ReceiveShadow) ? 1U : 0U) | (moved ? 2U : 0U)};
    table.write(row, floats.data(), uints.data());
}

// The instance cull (render/shader/cull.py): cooked for the CPU, which the host runs before the frame, and for the
// GPU, which the frame dispatches as the `instance_cull` pass. Its tables' layouts follow.
constexpr const char *instance_cull_program = "pipelines/instance_cull";
constexpr const char *device_instance_cull_program = "pipelines/high/instance_cull";
constexpr const char *instance_cull_label = "instance_cull";
constexpr u32 cull_workgroup = 64;
constexpr u32 cull_item_fields = 4;
constexpr u32 cull_accept = 0x100;
constexpr u32 cull_transform_fields = 12;
constexpr u32 cull_bounds_fields = 6;
constexpr u32 cull_planes_per_volume = 6;
constexpr u32 record_fields = sizeof(VernonRuntimeProviderDrawRecord) / sizeof(u32);

/// The cull's Tensor parameters. A table of `fields` per row; a list when `fields` is 0.
enum class CullTensor : u8 {
    Items,
    ItemPrefix,
    Transforms,
    Planes,
    Bounds,
    InstanceRows,
    MembershipBegin,
    MembershipBatches,
    BatchOffsets,
    Records,
    Rows,
    ItemViews,
};
constexpr usize cull_tensor_count = 12;

struct CullTensorLayout {
    const char *name;
    VernonDataType dtype;
    VernonValueAccess access;
    u32 fields;
    u32 usage;
};

constexpr std::array<CullTensorLayout, cull_tensor_count> cull_tensors{{
    {"items", VERNON_DATA_U32, VERNON_ACCESS_READ, cull_item_fields, VERNON_HAL_BUFFER_STORAGE},
    {"item_prefix", VERNON_DATA_U32, VERNON_ACCESS_READ, 0, VERNON_HAL_BUFFER_STORAGE},
    {"transforms", VERNON_DATA_F32, VERNON_ACCESS_READ, cull_transform_fields, VERNON_HAL_BUFFER_STORAGE},
    {"planes", VERNON_DATA_F32, VERNON_ACCESS_READ, 4, VERNON_HAL_BUFFER_STORAGE},
    {"bounds", VERNON_DATA_F32, VERNON_ACCESS_READ, cull_bounds_fields, VERNON_HAL_BUFFER_STORAGE},
    {"instance_rows", VERNON_DATA_U32, VERNON_ACCESS_READ, 0, VERNON_HAL_BUFFER_STORAGE},
    {"membership_begin", VERNON_DATA_U32, VERNON_ACCESS_READ, 0, VERNON_HAL_BUFFER_STORAGE},
    {"membership_batches", VERNON_DATA_U32, VERNON_ACCESS_READ, 0, VERNON_HAL_BUFFER_STORAGE},
    {"batch_offsets", VERNON_DATA_U32, VERNON_ACCESS_READ, 0, VERNON_HAL_BUFFER_STORAGE},
    {"records", VERNON_DATA_U32, VERNON_ACCESS_READ_WRITE, record_fields,
     VERNON_HAL_BUFFER_STORAGE | VERNON_HAL_BUFFER_INDIRECT},
    {"rows", VERNON_DATA_U32, VERNON_ACCESS_READ_WRITE, 0, vertex_buffer_usage},
    {"item_views", VERNON_DATA_U32, VERNON_ACCESS_READ_WRITE, 0, VERNON_HAL_BUFFER_STORAGE},
}};

constexpr const CullTensorLayout &cullLayout(CullTensor tensor) { return cull_tensors[static_cast<usize>(tensor)]; }

/// The shape `elements` 4-byte elements bind as: whole rows, and at least one, which the cull never reads when empty.
std::vector<u64> cullShape(CullTensor tensor, usize elements) {
    const u32 fields = cullLayout(tensor).fields;
    const u64 rows = std::max<u64>(fields == 0 ? elements : elements / fields, 1);
    return fields == 0 ? std::vector<u64>{rows} : std::vector<u64>{rows, fields};
}

/// The groups of `invocations` at one per invocation; a dispatch covers at least one.
u32 cullGroups(u64 invocations) {
    return static_cast<u32>(std::max<u64>((invocations + cull_workgroup - 1) / cull_workgroup, 1));
}

/// `volume` in the space of a proxy at `proxy`, for bounds there whose coordinates are at most `reach` in magnitude.
/// The planes take a slack covering the f32 rounding of the proxy's linear map, so a cull in that space still misses
/// nothing a cull of the placed bounds would report.
CullVolume localVolume(const CullVolume &volume, const ProxyTransform &proxy, f64 reach) {
    const Eigen::Matrix3d linear = (proxy.rotation.toRotationMatrix() * proxy.scale.asDiagonal()).cast<f64>();
    CullVolume local;
    local.classes = volume.classes;
    for (usize plane = 0; plane < volume.frustum.planes.size(); ++plane) {
        const geometry::PlaneSurface3d &world = volume.frustum.planes[plane];
        geometry::PlaneSurface3d &moved = local.frustum.planes[plane];
        moved.normal = linear.transpose() * world.normal;
        const f64 rounding =
            4.0 * std::numeric_limits<f32>::epsilon() * (linear.cwiseAbs().transpose() * world.normal.cwiseAbs()).sum();
        moved.distance = world.distance - world.normal.dot(proxy.translation) + (rounding * reach);
    }
    return local;
}

/// Places bounds in a proxy's space by the proxy's transform, whose matrix it forms once for all of them.
class BoundsPlacement {
public:
    explicit BoundsPlacement(const ProxyTransform &proxy)
        : translation_(proxy.translation),
          linear_((proxy.rotation.toRotationMatrix() * proxy.scale.asDiagonal()).cast<f64>()),
          magnitude_(linear_.cwiseAbs()) {}

    geometry::AxisAlignedBound3d place(const geometry::AxisAlignedBound3d &local) const {
        return geometry::AxisAlignedBound3d::fromCenter(translation_ + (linear_ * local.center()),
                                                        magnitude_ * local.halfExtent());
    }

private:
    Eigen::Vector3d translation_;
    Eigen::Matrix3d linear_;
    Eigen::Matrix3d magnitude_;
};

/// A range of `capacity` elements from `[0, end)` and the ranges of it no one holds, by offset, none adjacent to
/// another; the first that fits, else one at the end.
u32 allocateRange(std::map<u32, u32> &free_ranges, u32 &end, u32 capacity) {
    for (auto free = free_ranges.begin(); free != free_ranges.end(); ++free) {
        if (free->second < capacity) {
            continue;
        }
        const u32 offset = free->first;
        const u32 left = free->second - capacity;
        free_ranges.erase(free);
        if (left != 0) {
            free_ranges.emplace(offset + capacity, left);
        }
        return offset;
    }
    const u32 offset = end;
    end += capacity;
    return offset;
}

void freeRange(std::map<u32, u32> &free_ranges, u32 &end, u32 offset, u32 size) {
    if (size == 0) {
        return;
    }
    auto after = free_ranges.lower_bound(offset);
    if (after != free_ranges.end() && after->first == offset + size) {
        size += after->second;
        after = free_ranges.erase(after);
    }
    if (after != free_ranges.begin()) {
        const auto before = std::prev(after);
        if (before->first + before->second == offset) {
            offset = before->first;
            size += before->second;
            free_ranges.erase(before);
        }
    }
    if (offset + size == end) {
        end = offset;
        return;
    }
    free_ranges.emplace(offset, size);
}

/// `bounds` as the instance cull's f32 center and half extent, grown so they contain the f64 bounds.
void writeCullBounds(const geometry::AxisAlignedBound3d &bounds, f32 *out) {
    const Eigen::Vector3d center = bounds.center();
    const Eigen::Vector3d half = bounds.halfExtent();
    for (Eigen::Index axis = 0; axis < 3; ++axis) {
        const auto rounded = static_cast<f32>(center[axis]);
        const f64 reach = half[axis] + std::abs(center[axis] - static_cast<f64>(rounded));
        out[axis] = rounded;
        out[3 + axis] = std::nextafter(static_cast<f32>(reach), std::numeric_limits<f32>::infinity());
    }
}

/// Binds the `instances.*` group: `table`'s textures and `rows`'s row lists from element `offset` to their end.
Result<Unit, std::string> bindInstances(program::ProgramBindingSet &bindings, const std::string &prefix,
                                        const InstanceTable &table, const std::shared_ptr<backend::DeviceBuffer> &rows,
                                        u32 offset) {
    auto floats = programImageBinding(table.floats());
    if (!floats) {
        return Err(std::move(floats).unwrap_err());
    }
    auto uints = programImageBinding(table.uints());
    if (!uints) {
        return Err(std::move(uints).unwrap_err());
    }
    const u64 count = (rows->byteSize() / sizeof(u32)) - offset;
    for (auto bound :
         {bindings.bind(prefix + "instances.row", backend::table(rows, VERNON_DATA_U32, {count}, offset * sizeof(u32))),
          bindings.bind(prefix + "instances.transforms", floats.unwrap()),
          bindings.bind(prefix + "instances.ids", uints.unwrap())}) {
        if (!bound) {
            return bound;
        }
    }
    return Ok(unit);
}

/// The `shadows` constants of the shadow and color passes. Cascades past the fitted ones are never selected.
StructFields shadowFields(const CascadedShadows &shadows, const ShadowAtlas &atlas, u32 resolution,
                          const FrameShadows &frame) {
    std::vector<f64> casters(max_shadow_cascades * 16, 0.0);
    std::vector<f64> receivers(max_shadow_cascades * 16, 0.0);
    std::vector<f64> tiles(max_shadow_cascades * 4, 0.0);
    std::vector<f64> splits(max_shadow_cascades, 0.0);
    std::vector<f64> normal_offsets(max_shadow_cascades, 0.0);
    for (usize index = 0; index < shadows.cascades.size(); ++index) {
        const ShadowCascade &cascade = shadows.cascades[index];
        const std::vector<f64> caster = rowMajor(cascade.caster);
        const std::vector<f64> receiver = rowMajor(cascade.receiver);
        std::copy(caster.begin(), caster.end(), casters.begin() + static_cast<std::ptrdiff_t>(index * 16));
        std::copy(receiver.begin(), receiver.end(), receivers.begin() + static_cast<std::ptrdiff_t>(index * 16));
        const std::array<u32, 2> origin = atlas.tiles[index];
        tiles[(index * 4) + 0] = origin[0];
        tiles[(index * 4) + 1] = origin[1];
        tiles[(index * 4) + 2] = origin[0] + resolution - 1;
        tiles[(index * 4) + 3] = origin[1] + resolution - 1;
        splits[index] = cascade.split;
        normal_offsets[index] = frame.normal_offset * cascade.texel_size;
    }
    return {{"casters", std::move(casters)},
            {"receivers", std::move(receivers)},
            {"tiles", std::move(tiles)},
            {"splits", std::move(splits)},
            {"normal_offsets", std::move(normal_offsets)},
            {"view_forward", xyz0(shadows.view_forward)},
            {"blend", {frame.blend}},
            {"cascade_count", {static_cast<f64>(shadows.cascades.size())}}};
}

/// The sky light's spherical harmonics, one coefficient per texel (sky_light.py).
constexpr u32 sky_irradiance_coefficients = 9;
/// sky_light.py's FACE_SAMPLES: the projection reads the mip about this wide.
constexpr u32 sky_irradiance_face_samples = 16;

/// Trilinear and clamped, so rough reflections blend the sky's mips.
SamplerDescriptor3D environmentSampler() {
    SamplerDescriptor3D descriptor = clampedLinearSampler();
    descriptor.mipmap_mode = SamplerMipmapMode::Linear;
    return descriptor;
}

/// A black cube map, which casts no light, for frames without a sky's.
Result<TextureCubeMap, std::string> blackCubeMap() {
    TextureCubeMapDescriptor descriptor;
    descriptor.size = {1};
    const std::array<u8, 4> black{0, 0, 0, 255};
    std::array<TextureCubeUploadDescriptor, texture_cube_face_count> faces{};
    for (usize face = 0; face < faces.size(); ++face) {
        faces[face].array_layer = static_cast<u32>(face);
        faces[face].size = {1, 1};
        faces[face].data = black.data();
    }
    TextureCubeMap cube_map;
    auto created = cube_map.createTexture(defaultResidentStorage(), descriptor, {faces.data(), faces.size()});
    if (!created) {
        return Err("the placeholder sky: " + created.unwrap_err());
    }
    return Ok(std::move(cube_map));
}

/// Zero irradiance coefficients, for frame graphs without a sky light.
Result<Texture2D, std::string> blackIrradiance() {
    Texture2DDescriptor descriptor;
    descriptor.size = {sky_irradiance_coefficients, 1};
    descriptor.format = TextureFormat::RGBA16Float;
    // Half floats, whose zero is all zero bits.
    const std::array<u16, sky_irradiance_coefficients * 4> black{};
    Texture2DUploadDescriptor upload;
    upload.size = descriptor.size;
    upload.data_type = TextureDataType::Float16;
    upload.data = black.data();
    Texture2D texture;
    auto created = texture.createTexture(defaultResidentStorage(), descriptor, {&upload, 1});
    if (!created) {
        return Err("the placeholder sky irradiance: " + created.unwrap_err());
    }
    return Ok(std::move(texture));
}

/// The sky light's per-frame values: the irradiance projection's constants and the color passes' `environment`.
struct SkyLightValues {
    StructFields projection;
    std::vector<f64> environment;
};

SkyLightValues skyLightValues(const TextureCubeMap &sky, f32 intensity) {
    const TextureCubeMapDescriptor &descriptor = sky.descriptor();
    const f64 last_level = static_cast<f64>(descriptor.mip_levels - 1);
    const f64 lod =
        std::clamp(std::log2(static_cast<f64>(descriptor.size[0]) / static_cast<f64>(sky_irradiance_face_samples)), 0.0,
                   last_level);
    return {{{"lod", {lod}}, {"intensity", {intensity}}}, {last_level, intensity, 0.0, 0.0}};
}

Result<Unit, std::string> bindMaterial(program::ProgramBindingSet &bindings, const program::ProgramExecutable &program,
                                       const material::MaterialInstance &instance, const std::string &prefix,
                                       material::MaterialResourceResolver &resources) {
    auto compiled = material::MaterialBindings::compile(program, instance.parameters());
    if (!compiled) {
        return Err("material " + instance.id().string() + ": " + compiled.unwrap_err());
    }
    for (const auto &value : compiled.unwrap().values()) {
        auto bound = bindings.bindValue(prefix + value.parameter, value.bytes.data(), value.bytes.size());
        if (!bound) {
            return bound;
        }
    }
    for (const auto &image : compiled.unwrap().images()) {
        auto resolved = resources.image(image.texture, image.dimension);
        if (!resolved) {
            return Err(std::move(resolved).unwrap_err());
        }
        auto bound = bindings.bind(prefix + image.parameter, resolved.unwrap());
        if (!bound) {
            return bound;
        }
    }
    for (const auto &sampler : compiled.unwrap().samplers()) {
        auto resolved = resources.sampler(sampler.descriptor);
        if (!resolved) {
            return Err(std::move(resolved).unwrap_err());
        }
        auto bound = bindings.bind(prefix + sampler.parameter, resolved.unwrap());
        if (!bound) {
            return bound;
        }
    }
    return Ok(unit);
}

/// Binds the `opacity_mask.*` group of the masked depth Program; the mask texture's own sampler samples it.
Result<Unit, std::string> bindOpacityMask(program::ProgramBindingSet &bindings,
                                          const program::ProgramExecutable &program, const material::OpacityMask &mask,
                                          material::MaterialResourceResolver &resources) {
    const program::ProgramParameter *constants = program.findParameter(mask_constants);
    if (constants == nullptr) {
        return Err("masked depth Program has no opacity mask constants");
    }
    std::vector<f64> channel(4, 0.0);
    channel[mask.channel] = 1.0;
    auto packed = packStruct(*constants, {{"channel", std::move(channel)}, {"cutoff", {mask.cutoff}}});
    if (!packed) {
        return Err(std::move(packed).unwrap_err());
    }
    auto texture = asset::AssetService::load<Texture2D>(mask.texture);
    if (!texture) {
        return Err("opacity mask texture " + mask.texture.string() + ": " + texture.unwrap_err());
    }
    auto image = resources.image(mask.texture, VERNON_TEXTURE_2D);
    if (!image) {
        return Err(std::move(image).unwrap_err());
    }
    auto sampler = resources.sampler(texture.unwrap()->defaultSampler());
    if (!sampler) {
        return Err(std::move(sampler).unwrap_err());
    }
    for (auto bound : {bindings.bindValue(mask_constants, packed.unwrap().data(), packed.unwrap().size()),
                       bindings.bind("opacity_mask.texture", image.unwrap()),
                       bindings.bind("opacity_mask.sampler", sampler.unwrap())}) {
        if (!bound) {
            return bound;
        }
    }
    return Ok(unit);
}

} // namespace

struct ScenePasses::State final : GeometryPassContext {
    struct PipelineKey {
        ScenePass pass{};
        std::string bundle;
        GeometryKindId kind{};

        friend bool operator<(const PipelineKey &left, const PipelineKey &right) {
            if (std::tie(left.pass, left.bundle) != std::tie(right.pass, right.bundle)) {
                return std::tie(left.pass, left.bundle) < std::tie(right.pass, right.bundle);
            }
            return std::less<GeometryKindId>{}(left.kind, right.kind);
        }
    };

    using PreparedPipeline = ConformedProgram;

    struct GeometryMirror {
        GeometryHandle handle;
        u64 revision{};
        /// The row's `Geometry::writes` the device holds.
        u64 writes{};
        GeometryKindId kind{};
        std::vector<GeometrySection> sections;
        std::unique_ptr<GeometryRowMirror> row;
    };

    struct KindState {
        const GeometryKindPasses *passes{};
        std::unique_ptr<GeometryKindState> state;
    };

    /// The pipelines a material's sections of one geometry kind draw with, by pass; each is prepared on first use.
    struct KindPipelines {
        GeometryKindId kind{};
        std::array<const PreparedPipeline *, scene_pass_count> passes{};
    };

    struct MaterialMirror {
        MaterialInstanceHandle handle;
        u64 revision{};
        MaterialInstanceTable::Instance instance;
        // The StaticMesh pipeline of the blend's color pass, which `set` is sealed against.
        const PreparedPipeline *pipeline{};
        SealedSet set;
        // The set its depth and shadow draws bind in the material slot, sealed against its StaticMesh depth pipeline:
        // the `material.*` the surface's depth Program reflects, which its `vertex()` may read, and `opacity_mask.*`
        // when masked. The shadow Program of the blend reads the same endpoints. Null for blends that cast no depth.
        SealedSet raster;
        std::vector<KindPipelines> kind_pipelines;
    };

    /// The atlas tile of one cascade and the set selecting its caster matrix.
    struct ShadowTile {
        SealedSet set;
        std::array<u32, 4> viewport{};
    };

    /// The instances of one section key in one pass. Sets are named, not held: their mirrors hold them through the
    /// frame that collects the draw, and the pass's recording holds those of the draws it was recorded from, so no
    /// other set shares their addresses while a recorded draw is compared. In the shadow and depth passes the material
    /// slot holds the raster set, null for sections whose material neither masks nor deforms.
    struct Draw {
        const PreparedPipeline *pipeline{};
        const program::ProgramSealedBindingSet *material{};
        const program::ProgramSealedBindingSet *geometry{};
        /// The table and the range of the pass's row lists the instances read; null in a batch until it is collected.
        const program::ProgramSealedBindingSet *instances{};
        /// The geometry's `surfaceData` in the color passes; null in the other passes.
        const program::ProgramSealedBindingSet *geometry_data{};
        program::ProgramIndexedDraw indexed;
        /// The debug group of the material instance in the color passes; null in the other passes.
        const std::string *group{};
        /// The cascade a shadow pass draw renders into; null in the other passes.
        const ShadowTile *tile{};
        /// Translucent pass only: the squared distance from the camera to the bounds center of the draw's farthest
        /// proxy, and (proxy slot << 32 | section) of that proxy, which orders sections of equal distance.
        f64 distance{};
        u64 sequence{};
    };

    /// The members of a draw, proxies whose sections share its pipeline, sets and index range. `offset` is the first
    /// element of its range of the pass's row lists, which holds a row per member; culling writes the visible
    /// members' rows at its start.
    struct Batch {
        Draw draw;
        /// The depth pipeline of the geometry's kind, which the batch's instance set is sealed against.
        const PreparedPipeline *seal{};
        /// Its memberships; the rows of their instances, which its range of the row lists holds room for; and of the
        /// frame being collected, how many of those are visible.
        u32 members{};
        u32 room{};
        u32 visible{};
        u32 offset{};
        /// The shadow pass's cascade; 0 in the other passes.
        u32 cascade{};
    };

    /// A batch of a pass a proxy joins, or for the translucent pass, a translucent member.
    struct Membership {
        u32 pass{};
        u32 index{};
    };

    /// A translucent section of a proxy; each frame draws the visible ones back to front, one draw per run of equal
    /// draws.
    struct TranslucentMember {
        Draw draw;
        const PreparedPipeline *seal{};
        u32 proxy{};
    };

    struct CachedSet {
        SealedSet set;
        bool used{};
    };

    /// Orders batches as they record: by tile first, since each tile switch sets the viewport and scissor, then so
    /// that consecutive draws rebind few sets.
    using SectionKey =
        std::tuple<const ShadowTile *, const PreparedPipeline *, const program::ProgramSealedBindingSet *,
                   const program::ProgramSealedBindingSet *, const program::ProgramSealedBindingSet *,
                   const std::string *, const VernonHalBuffer *, usize, usize, const void *, u32, usize, i32>;
    struct SectionOrder {
        static SectionKey key(const Draw &draw) {
            const auto &index = draw.indexed.index;
            return SectionKey{draw.tile,
                              draw.pipeline,
                              draw.material,
                              draw.geometry,
                              draw.geometry_data,
                              draw.group,
                              index.buffer,
                              index.byte_offset,
                              index.byte_size,
                              index.retained_resource.get(),
                              index.index_count,
                              draw.indexed.first_index_byte_offset,
                              draw.indexed.base_vertex};
        }
        bool operator()(const Draw &left, const Draw &right) const { return key(left) < key(right); }
    };
    struct SectionHash {
        template <typename T> static u64 bits(const T &field) {
            if constexpr (std::is_pointer_v<T>) {
                return static_cast<u64>(reinterpret_cast<uintptr_t>(field));
            } else {
                return static_cast<u64>(field);
            }
        }
        usize operator()(const SectionKey &key) const {
            u64 seed = 0;
            std::apply(
                [&seed](const auto &...field) {
                    ((seed = (seed ^ bits(field)) * 0x9E3779B97F4A7C15ULL, seed ^= seed >> 29), ...);
                },
                key);
            return static_cast<usize>(seed);
        }
    };
    using KeyedSections = std::unordered_map<SectionKey, usize, SectionHash>;
    /// A pass's batches by section key, in recording order.
    using OrderedSections = std::vector<const KeyedSections::value_type *>;

    struct RowRange {
        u32 offset{};
        u32 capacity{};
        /// The batch build that last placed a batch in it.
        u64 placed{};
    };

    /// A pass's instance row lists on the device and the sets binding them whole, one per sealing pipeline.
    struct PassRows {
        std::vector<Batch> batches;
        std::vector<u32> rows;
        /// What the buffer holds.
        std::vector<u32> uploaded;
        std::shared_ptr<backend::DeviceBuffer> buffer;
        /// The row of `buffer` the lists start at: zero, but for an opaque pass with `device_cull`, whose lists are its
        /// range of the cull's rows, which the host never holds, so `rows` only sizes them.
        u32 base{};
        /// By the depth pipeline each set is sealed against.
        std::map<const PreparedPipeline *, CachedSet> sets;
        // The range of the row lists each batch of the opaque passes holds, by its draw. A batch keeps its range while
        // its members fit, so its first instance, and the draws recorded with it, outlive batches joining or leaving
        // around it: proxies streaming in and out then change only the draws of the batches they join or leave.
        std::unordered_map<SectionKey, RowRange, SectionHash> ranges;
        // Ranges no batch holds, by offset, none adjacent to another; and the end of the ranges handed out.
        std::map<u32, u32> free_ranges;
        u32 end{};
        /// How many times the batches were placed, which stamps the ranges each placement keeps.
        u64 placements{};
    };

    /// Farthest first, so each blended surface composites over everything behind it.
    static bool backToFront(const Draw &left, const Draw &right) {
        return std::make_tuple(-left.distance, left.sequence) < std::make_tuple(-right.distance, right.sequence);
    }

    /// Equal sequences of such draws record equal commands but for the draws' values, which `setDraw` replaces.
    static bool sameStructure(const Draw &left, const Draw &right) {
        return left.pipeline == right.pipeline && left.material == right.material && left.geometry == right.geometry &&
               left.instances == right.instances && left.geometry_data == right.geometry_data &&
               left.group == right.group && left.tile == right.tile &&
               program::sameIndexRange(left.indexed.index, right.indexed.index);
    }

    /// Whether the sections draw with one draw: equal in everything but their instances.
    static bool sameSection(const Draw &left, const Draw &right) {
        const auto &a = left.indexed;
        const auto &b = right.indexed;
        return left.pipeline == right.pipeline && left.material == right.material && left.geometry == right.geometry &&
               left.geometry_data == right.geometry_data && left.group == right.group && left.tile == right.tile &&
               program::sameIndexRange(a.index, b.index) && a.index.index_count == b.index.index_count &&
               a.first_index_byte_offset == b.first_index_byte_offset && a.base_vertex == b.base_vertex;
    }

    static bool sameValues(const program::ProgramIndexedDraw &left, const program::ProgramIndexedDraw &right) {
        return left.index.index_count == right.index.index_count &&
               left.first_index_byte_offset == right.first_index_byte_offset && left.base_vertex == right.base_vertex &&
               left.instance_count == right.instance_count && left.first_instance == right.first_instance;
    }

    /// The draws a pass's recording was recorded from, in recording order, and the command of each.
    struct RecordedPass {
        std::vector<Draw> draws;
        std::vector<usize> commands;
    };

    RenderScene *scene{};
    const GeometryTable *geometry{};
    const MaterialInstanceTable *materials{};
    ShadowSettings shadow_settings;
    ShadowAtlas shadow_atlas;
    // Set once linked; the feature serves this graph only.
    RenderGraph *graph{};
    std::array<GraphPass, scene_pass_count> passes;
    GraphTexture shadow_map;
    // The sky light: the cube map the color passes reflect, which the projection pass turns into the irradiance
    // coefficients they read. Without `sky_light` there is no projection pass: the black placeholders are bound
    // instead, and the frame's cube map, if any, is ignored.
    bool sky_light{false};
    GraphTexture environment;
    GraphTexture sky_irradiance;
    GraphPass irradiance_pass;
    TextureCubeMap black_sky;
    Texture2D black_irradiance;

    std::map<PipelineKey, PreparedPipeline> pipelines;
    // Made when a row of the kind is first mirrored. Declared before `geometry_mirror`, whose row mirrors may refer to
    // their kind's state, so it is destroyed after them.
    std::map<GeometryKindId, KindState> kind_states;
    std::vector<Option<GeometryMirror>> geometry_mirror;
    std::vector<Option<MaterialMirror>> material_mirror;
    InstanceTable instances{instance_float_texels, instance_uint_texels};
    // By proxy slot: the instance row of each of the proxy's instances, and the flags of `batch_flags` they were last
    // written with.
    std::vector<std::vector<u32>> proxy_rows;
    std::vector<ProxyFlags> row_flags;
    // Set by every change to what draws together: proxies added, removed or given other geometry, materials or flags
    // of `batch_flags`, kind data their geometry set changes with, and mirrors rebuilt or dropped, which replaces sets
    // the batches name.
    bool batches_stale{true};
    // By proxy slot, the geometry set its batches name; null for proxies batched invisible.
    std::vector<const program::ProgramSealedBindingSet *> batched_geometry_sets;
    // Proxies given other kind data since the last frame, whose batches stay unless their geometry set changes.
    std::vector<RenderProxyHandle> reposed;
    std::array<PassRows, scene_pass_count> pass_rows;
    std::vector<TranslucentMember> translucent;
    // The rows of the translucent members' instances, which the translucent pass's row lists hold room for.
    u32 translucent_room{};
    // The world bounds of every proxy by slot, classed as last batched: `cull_drawn` for visible proxies, with
    // `cull_casts` for those with an opaque or masked section that casts shadows.
    CullTree cull_tree;
    u32 drawn_proxies{};
    // As last batched, by proxy slot and cull volume (0 the view, 1 + c the casters of cascade c), the memberships the
    // volume seeing the proxy fills: `memberships` from `membership_begin[slot * cullVolumes() + volume]` to the next.
    std::vector<u32> membership_begin;
    std::vector<Membership> memberships;
    // By proxy slot, as its rows were last written.
    std::vector<ProxyTransform> proxy_transforms;
    // By proxy slot, for proxies of more than one instance: a tree of their instances' bounds in the proxy's space,
    // indexed by instance, and the largest magnitude of a coordinate in it.
    std::vector<std::unique_ptr<CullTree>> local_trees;
    std::vector<f64> local_reach;
    // By proxy slot, as its bounds were last placed: the largest `maxVertexOffset` of its section materials, which
    // its bounds in both trees are grown by.
    std::vector<f64> vertex_reach;
    // Set when a material mirror is rebuilt with another `maxVertexOffset`, so proxies drawing it re-place.
    bool vertex_reach_stale{false};
    // Scratch of collectDraws: the volumes, by proxy slot the volumes that see the proxy, and the proxies some volume
    // sees in the order first seen.
    std::vector<CullVolume> cull_volumes;
    CullLists visible_lists;
    std::vector<u8> slot_volumes;
    std::vector<u32> visible_slots;

    // The instance cull (render/shader/cull.py), which writes the opaque passes' rows and instance counts. With
    // `device_cull` it is the frame's `cull_pass` over the device copies of its tables in `cull_buffers`: the opaque
    // passes then draw its records as device streams and its rows through their instance sets, and nothing returns
    // to the host. Otherwise the host runs `cull_schedule` before the frame over the tables themselves.
    bool device_cull{false};
    GraphPass cull_pass;
    std::array<std::shared_ptr<backend::DeviceBuffer>, cull_tensor_count> cull_buffers;
    // The device tables that no longer match their host tables: the instance tables when a range changes, the
    // batch tables when the batches are built. The frame's tables upload every frame.
    bool instance_tables_stale{true};
    bool batch_tables_stale{true};
    std::shared_ptr<program::ProgramExecutable> cull_program;
    std::unique_ptr<program::ProgramBindingSet> cull_bindings;
    std::unique_ptr<program::ProgramSchedule> cull_schedule;
    bool cull_bound{false};
    // By slot of a proxy with a local tree, its range of `cull_bounds` (in the proxy's space) and `cull_rows`, which
    // hold its instances' bounds and rows from the range's offset; ranges of `[0, cull_end)` no proxy holds, as
    // `PassRows::free_ranges`; and the elements the ranges hold.
    std::vector<RowRange> cull_ranges;
    std::map<u32, u32> cull_free;
    u32 cull_end{};
    u32 cull_held{};
    std::vector<f32> cull_bounds;
    std::vector<u32> cull_rows;
    // As last batched, the batches of the shadow, depth and forward passes as one list, each pass's from its
    // `batch_base`: the memberships of `membership_begin`'s keys in those passes as `cull_begin` and `cull_batches`;
    // each batch's first row in the passes' row lists as one, each pass's from its `row_base`; and each batch's
    // record, whose instance count the cull zeroes and counts every frame.
    std::array<u32, scene_pass_count> batch_base{};
    std::array<u32, scene_pass_count> row_base{};
    std::vector<u32> cull_begin;
    std::vector<u32> cull_batches;
    std::vector<u32> batch_rows;
    std::vector<VernonRuntimeProviderDrawRecord> batch_records;
    // Scratch of each frame: the cull's items, their prefix sums of instances, transforms and visible instances in
    // the view; the volumes' planes; and the passes' row lists it writes on the host.
    std::vector<u32> cull_items;
    std::vector<u32> item_prefix;
    std::vector<f32> item_transforms;
    std::vector<u32> item_views;
    std::vector<f32> cull_planes;
    std::vector<u32> culled_rows;
    std::vector<VernonHalBufferWrite> row_writes;
    // As each opaque pass last recorded with `device_cull`: the records buffer its streams read, from its batch base.
    std::array<std::pair<const backend::DeviceBuffer *, u32>, scene_pass_count> streamed{};
    // Per opaque pass, whether its recording draws the batches with the instance sets they have now, so a frame
    // only gives it the cull's instance counts.
    std::array<bool, scene_pass_count> structure_current{};
    // One per cascade of the settings; draws point into it, so it is never resized after link.
    std::vector<ShadowTile> shadow_tiles;
    CascadedShadows cascades;
    // Scratch of each frame: its draws, compared with `recorded` before the pass records them.
    std::array<std::vector<Draw>, scene_pass_count> collected;
    // None until the pass records, and after a frame fails to prepare.
    std::array<Option<RecordedPass>, scene_pass_count> recorded;
    // Scratch of buildBatches: the mirror of each section of the proxy being batched.
    std::vector<MaterialMirror *> section_materials;
    /// An instance of a translucent member the view sees, at its squared distance from the camera.
    struct VisibleTranslucent {
        const TranslucentMember *member{};
        f64 distance{};
        u32 row{};
    };
    // Scratch of collectDraws, back to front.
    std::vector<VisibleTranslucent> visible_translucent;

    std::unique_ptr<material::AssetMaterialResourceResolver> resources;
    // The color passes' placeholders; null for the shadow and depth passes, which have no `material.*` parameters.
    std::array<MaterialInstanceTable::Instance, scene_pass_count> placeholder_materials;
    MeshBuffers placeholder_mesh;
    // The `instances.*` placeholders: one zero row and a row list naming it.
    InstanceTable placeholder_instances{instance_float_texels, instance_uint_texels};
    std::shared_ptr<backend::DeviceBuffer> placeholder_rows;
    SceneTelemetry telemetry;
    /// Whether the newest frame was culled on the device and not yet read back by `settle`.
    bool cull_unsettled{};
    /// The draws of each opaque pass that `settle` read back for the newest frame; none until then.
    std::array<Option<u64>, scene_pass_count> device_draws;

    std::vector<Draw> &passDraws(ScenePass pass) { return collected[index(pass)]; }

    /// The draws the pass's recording was recorded from; none before it records.
    const std::vector<Draw> &recordedDraws(ScenePass pass) const {
        static const std::vector<Draw> none;
        const Option<RecordedPass> &entry = recorded[index(pass)];
        return entry ? entry->draws : none;
    }

    GraphPass graphPass(ScenePass pass) const { return passes[index(pass)]; }

    Result<const PreparedPipeline *, std::string> prepare(ScenePass pass, const std::string &bundle,
                                                          GeometryKindId kind, const std::string *surface) {
        const PipelineKey key{pass, bundle, kind};
        if (const auto found = pipelines.find(key); found != pipelines.end()) {
            return Ok<const PreparedPipeline *>(&found->second);
        }
        auto variant = material::materialProgramVariant(geometryIdentity(kind), surface);
        if (!variant) {
            return Err(std::move(variant).unwrap_err());
        }
        auto conformed = conformProgram(*graph, graphPass(pass), bundle, std::move(variant).unwrap());
        if (!conformed) {
            return Err("geometry " + kind->name() + ": " + conformed.unwrap_err());
        }
        ++telemetry.pipeline_builds;
        const auto inserted = pipelines.emplace(key, std::move(conformed).unwrap());
        return Ok<const PreparedPipeline *>(&inserted.first->second);
    }

    Result<const PreparedPipeline *, std::string> depthPipeline(GeometryKindId kind) override {
        return prepare(ScenePass::Depth, depth_bundle, kind, nullptr);
    }

    Result<const PreparedPipeline *, std::string> forwardPipeline(GeometryKindId kind) override {
        return colorPipeline(placeholder_materials[index(ScenePass::Forward)]->material(), kind);
    }

    material::MaterialResourceResolver &materialResources() override { return *resources; }

    void countKindDataUpload() override { ++telemetry.kind_data_uploads; }

    Result<const PreparedPipeline *, std::string> shadowPipeline(GeometryKindId kind) {
        return prepare(ScenePass::Shadow, shadow_bundle, kind, nullptr);
    }

    Result<const PreparedPipeline *, std::string> colorPipeline(const material::Material &material,
                                                                GeometryKindId kind) {
        return prepare(colorPass(material.blend()).pass, colorBundle(material), kind, &material.surface());
    }

    /// The pipeline of `material`'s Program for the depth or shadow `pass`, which runs its surface's `vertex()`.
    Result<const PreparedPipeline *, std::string> rasterPipeline(const material::Material &material,
                                                                 GeometryKindId kind, ScenePass pass) {
        return prepare(pass, rasterBundle(material, pass), kind, &material.surface());
    }

    /// The pipeline `material`'s sections of `kind` draw with in `pass`, which is their color pass or a pass they cast
    /// or prepass depth in.
    Result<const PreparedPipeline *, std::string> sectionPipeline(MaterialMirror &material, GeometryKindId kind,
                                                                  ScenePass pass) {
        auto entry = std::find_if(material.kind_pipelines.begin(), material.kind_pipelines.end(),
                                  [&](const KindPipelines &pipelines) { return pipelines.kind == kind; });
        if (entry == material.kind_pipelines.end()) {
            entry = material.kind_pipelines.insert(entry, {kind, {}});
        }
        const PreparedPipeline *&cached = entry->passes[index(pass)];
        if (cached != nullptr) {
            return Ok(cached);
        }
        Result<const PreparedPipeline *, std::string> prepared = Ok<const PreparedPipeline *>(nullptr);
        switch (pass) {
        case ScenePass::Shadow:
        case ScenePass::Depth:
            prepared = rasterPipeline(material.instance->material(), kind, pass);
            break;
        case ScenePass::Forward:
        case ScenePass::Translucent:
            prepared = colorPipeline(material.instance->material(), kind);
            break;
        }
        if (prepared) {
            cached = prepared.unwrap();
        }
        return prepared;
    }

    Result<Unit, std::string> loadPlaceholderMaterial(ScenePass pass, const char *id) {
        auto placeholder = asset::AssetService::load<material::MaterialInstance>(id);
        if (!placeholder) {
            return Err("frame needs material " + std::string(id) + ": " + placeholder.unwrap_err());
        }
        placeholder_materials[index(pass)] = placeholder.unwrap().shared();
        if (colorPass(placeholder_materials[index(pass)]->material().blend()).pass != pass) {
            return Err("material " + std::string(id) + " does not draw in pass " + pass_labels[index(pass)]);
        }
        return Ok(unit);
    }

    Result<GraphPassDesc, std::string> passDesc(ScenePass pass, FrameStage stage) const {
        const MaterialInstanceTable::Instance &placeholder = placeholder_materials[index(pass)];
        const material::Material *material = placeholder != nullptr ? &placeholder->material() : nullptr;
        auto variant = material::materialProgramVariant(geometryIdentity(staticMeshKind()),
                                                        material != nullptr ? &material->surface() : nullptr);
        if (!variant) {
            return Err(std::move(variant).unwrap_err());
        }
        std::string program;
        switch (pass) {
        case ScenePass::Shadow:
            program = shadow_bundle;
            break;
        case ScenePass::Depth:
            program = depth_bundle;
            break;
        case ScenePass::Forward:
        case ScenePass::Translucent:
            program = colorBundle(*material);
            break;
        }
        return Ok(GraphPassDesc{pass_labels[index(pass)], stage, std::move(program), std::move(variant).unwrap(),
                                GraphPassKind::Recorded});
    }

    Result<Unit, std::string> setup(RenderGraphBuilder &builder, const FrameTargets &targets) {
        auto valid = shadow_settings.validate();
        if (!valid) {
            return valid;
        }
        shadow_atlas = ShadowAtlas::layout(shadow_settings);
        for (auto loaded : {loadPlaceholderMaterial(ScenePass::Forward, forward_material),
                            loadPlaceholderMaterial(ScenePass::Translucent, translucent_material)}) {
            if (!loaded) {
                return loaded;
            }
        }
        auto buffers = MeshBuffers::placeholder();
        if (!buffers) {
            return Err(std::move(buffers).unwrap_err());
        }
        placeholder_mesh = std::move(buffers).unwrap();
        const u32 placeholder_row = placeholder_instances.allocate();
        const std::array<f32, instance_float_texels * 4> zero_floats{};
        const std::array<u32, instance_uint_texels> zero_uints{};
        placeholder_instances.write(placeholder_row, zero_floats.data(), zero_uints.data());
        auto placeholder_table = placeholder_instances.flush();
        if (!placeholder_table) {
            return Err(std::move(placeholder_table).unwrap_err());
        }
        auto rows = backend::upload(std::vector<u32>{placeholder_row}, vertex_buffer_usage);
        if (!rows) {
            return Err(std::move(rows).unwrap_err());
        }
        placeholder_rows = std::move(rows).unwrap();
        shadow_map = builder.createTexture({"shadow_map", TextureDimension::Texture2D, TextureFormat::D32Float,
                                            std::array<u32, 3>{shadow_atlas.extent[0], shadow_atlas.extent[1], 1},
                                            TextureLifetime::Frame, true});
        auto black = blackCubeMap();
        if (!black) {
            return Err(std::move(black).unwrap_err());
        }
        black_sky = std::move(black).unwrap();
        environment = builder.importTexture("surface_environment", TextureDimension::Cube, TextureFormat::RGBA16Float);
        if (sky_light) {
            sky_irradiance =
                builder.createTexture({"sky_irradiance", TextureDimension::Texture2D, TextureFormat::RGBA16Float,
                                       std::array<u32, 3>{sky_irradiance_coefficients, 1, 1}});
            irradiance_pass =
                builder.addPass(fullscreenPass("sky_irradiance", FrameStage::Precompute, "pipelines/sky/irradiance"))
                    .value("constants")
                    .texture("environment", environment)
                    .color({0, sky_irradiance, program::ProgramAttachmentLoadOperation::Discard})
                    .pass();
        } else {
            auto coefficients = blackIrradiance();
            if (!coefficients) {
                return Err(std::move(coefficients).unwrap_err());
            }
            black_irradiance = std::move(coefficients).unwrap();
            sky_irradiance =
                builder.importTexture("sky_irradiance", TextureDimension::Texture2D, TextureFormat::RGBA16Float);
        }
        // Per-draw groups bind placeholders that every draw's sets override (frame_graph.md section 8, decision 1).
        const PlaceholderBinder geometry_placeholder =
            [this](program::ProgramBindingSet &bindings, const program::ProgramExecutable &,
                   const std::string &prefix) { return placeholder_mesh.bind(bindings, prefix, mesh_geometry_group); };
        const PlaceholderBinder instance_placeholder = [this](program::ProgramBindingSet &bindings,
                                                              const program::ProgramExecutable &,
                                                              const std::string &prefix) {
            return bindInstances(bindings, prefix, placeholder_instances, placeholder_rows, 0);
        };
        const auto material_placeholder = [this](ScenePass pass) -> PlaceholderBinder {
            return [this, pass](program::ProgramBindingSet &bindings, const program::ProgramExecutable &program,
                                const std::string &prefix) {
                return bindMaterial(bindings, program, *placeholder_materials[index(pass)], prefix, *resources);
            };
        };
        const std::array<FrameStage, scene_pass_count> stages{FrameStage::Shadows, FrameStage::Depth,
                                                              FrameStage::Opaque, FrameStage::Translucent};
        for (usize pass_index = 0; pass_index < scene_pass_count; ++pass_index) {
            const auto pass = static_cast<ScenePass>(pass_index);
            auto desc = passDesc(pass, stages[pass_index]);
            if (!desc) {
                return Err(std::move(desc).unwrap_err());
            }
            PassBuilder declared = builder.addPass(std::move(desc).unwrap());
            declared.perDraw(mesh_geometry_group, geometry_placeholder)
                .perDraw(instance_group, instance_placeholder)
                .value("view");
            using Load = program::ProgramAttachmentLoadOperation;
            switch (pass) {
            case ScenePass::Shadow:
                declared.perDraw(cascade_group).value("shadows").depth({shadow_map, Load::Clear});
                break;
            case ScenePass::Depth:
                declared.depth({targets.scene_depth, Load::Clear});
                break;
            case ScenePass::Forward:
            case ScenePass::Translucent: {
                // Forward clears the color, ID and motion targets and tests against the prepass's depth; the
                // translucent pass composites over what forward and the sky wrote.
                const Load load = pass == ScenePass::Forward ? Load::Clear : Load::Preserve;
                declared.perDraw(material_group, material_placeholder(pass))
                    .value("lighting")
                    .value("shadows")
                    .texture("shadow_map", shadow_map)
                    .texture("sky_irradiance", sky_irradiance)
                    .texture("environment", environment)
                    .sampler("environment_sampler", environmentSampler())
                    .depth({targets.scene_depth, Load::Preserve})
                    .color({0, targets.hdr_color, load})
                    .color({1, targets.object_ids, load})
                    .color({2, targets.object_motion, load});
                break;
            }
            }
            passes[pass_index] = declared.pass();
        }
        return device_cull ? declareCull(builder) : Ok(unit);
    }

    /// The device cull runs before the shadow pass, the first that draws its records.
    Result<Unit, std::string> declareCull(RenderGraphBuilder &builder) {
        PassBuilder cull = builder.addPass({instance_cull_label, FrameStage::Precompute, device_instance_cull_program});
        for (usize tensor = 0; tensor < cull_tensor_count; ++tensor) {
            const CullTensorLayout &layout = cull_tensors[tensor];
            const auto id = static_cast<CullTensor>(tensor);
            auto created = backend::DeviceBuffer::create(std::max<usize>(layout.fields, 1) * sizeof(u32), layout.usage);
            if (!created) {
                return Err(std::string("instance cull ") + layout.name + ": " + created.unwrap_err());
            }
            cull_buffers[tensor] = std::move(created).unwrap();
            cull.buffer(layout.name,
                        backend::table(cull_buffers[tensor], layout.dtype, cullShape(id, 0), 0, layout.access));
        }
        for (const char *value : {"item_count", "total", "volumes", "batches", "reset_groups", "groups"}) {
            cull.value(value);
        }
        cull_pass = cull.pass();
        return Ok(unit);
    }

    /// Every shadow pipeline reads the same `cascade.*` endpoint, so one set per cascade serves them all.
    Result<Unit, std::string> createShadowTiles(const PreparedPipeline &pipeline) {
        const program::ProgramParameter *constants = pipeline.program->findParameter(cascade_constants);
        if (constants == nullptr) {
            return Err("shadow Program has no cascade constants");
        }
        shadow_tiles.clear();
        for (u32 cascade = 0; cascade < shadow_settings.cascades; ++cascade) {
            auto packed = packStruct(*constants, {{"index", {static_cast<f64>(cascade)}}});
            if (!packed) {
                return Err(std::move(packed).unwrap_err());
            }
            program::ProgramBindingSet set(pipeline.program);
            auto bound = set.bindValue(cascade_constants, packed.unwrap().data(), packed.unwrap().size());
            if (!bound) {
                return bound;
            }
            auto sealed = sealSet(set, pipeline);
            if (!sealed) {
                return Err(std::move(sealed).unwrap_err());
            }
            const std::array<u32, 2> origin = shadow_atlas.tiles[cascade];
            const u32 size = shadow_settings.resolution;
            shadow_tiles.push_back({std::move(sealed).unwrap(), {origin[0], origin[1], size, size}});
        }
        return Ok(unit);
    }

    Result<Unit, std::string> loadCull() {
        auto asset = asset::AssetService::load<program::ProgramAsset>(instance_cull_program);
        if (!asset) {
            return Err(std::string("frame needs Program ") + instance_cull_program + ": " + asset.unwrap_err());
        }
        auto executable = asset.unwrap()->resolve();
        if (!executable) {
            return Err(std::move(executable).unwrap_err());
        }
        auto schedule = program::ProgramSchedule::link(executable.unwrap());
        if (!schedule) {
            return Err(std::move(schedule).unwrap_err());
        }
        cull_program = executable.unwrap();
        cull_bindings = std::make_unique<program::ProgramBindingSet>(cull_program);
        cull_bound = false;
        cull_schedule = std::move(schedule).unwrap();
        return Ok(unit);
    }

    Result<Unit, std::string> linked(RenderGraph &linked_graph) {
        graph = &linked_graph;
        // The passes' own variants: placeholders are sealed and shaped against them.
        auto depth = depthPipeline(staticMeshKind());
        if (!depth) {
            return Err(std::move(depth).unwrap_err());
        }
        for (const ScenePass pass : {ScenePass::Forward, ScenePass::Translucent}) {
            auto color = colorPipeline(placeholder_materials[index(pass)]->material(), staticMeshKind());
            if (!color) {
                return Err(std::move(color).unwrap_err());
            }
        }
        auto shadow = shadowPipeline(staticMeshKind());
        if (!shadow) {
            return Err(std::move(shadow).unwrap_err());
        }
        auto tiles = createShadowTiles(*shadow.unwrap());
        if (!tiles) {
            return tiles;
        }
        if (!device_cull) {
            auto cull = loadCull();
            if (!cull) {
                return cull;
            }
        }
        // Every proxy gets its row and bounds now, so the pending delta carries nothing they lack.
        std::vector<CullTree::Entry> entries;
        entries.reserve(scene->proxies().size());
        for (const RenderProxy &proxy : scene->proxies()) {
            writeRows(proxy);
            (void)refreshVertexReach(proxy);
            placeInstances(proxy);
            entries.push_back({proxy.handle.index, cullBounds(proxy), 0});
        }
        cull_tree.build(entries);
        (void)scene->consumeDelta();
        batches_stale = true;
        return synchronizeTables();
    }

    /// Gives the proxy a row per instance and writes them.
    void writeRows(const RenderProxy &proxy) {
        const u32 slot = proxy.handle.index;
        if (proxy_rows.size() <= slot) {
            proxy_rows.resize(slot + 1);
            row_flags.resize(slot + 1);
            proxy_transforms.resize(slot + 1);
        }
        proxy_transforms[slot] = proxy.transform;
        std::vector<u32> &rows = proxy_rows[slot];
        while (rows.size() > proxy.instanceCount()) {
            instances.release(rows.back());
            rows.pop_back();
        }
        while (rows.size() < proxy.instanceCount()) {
            rows.push_back(instances.allocate());
        }
        for (u32 instance = 0; instance < rows.size(); ++instance) {
            writeInstance(instances, rows[instance], proxy, instance);
        }
        row_flags[slot] = proxy.flags & batch_flags;
        telemetry.instance_writes += rows.size();
    }

    /// How far the vertex functions of the proxy's section materials move its vertices, in world meters.
    f64 materialReach(const RenderProxy &proxy) const {
        f64 reach = 0.0;
        for (u32 section = 0; section < proxy.sections.count; ++section) {
            const Option<MaterialInstanceHandle> handle = scene->sectionMaterial(proxy.handle, section);
            if (!handle) {
                continue;
            }
            const ConstOptionRef<MaterialInstanceTable::Row> row = materials->find(*handle);
            if (row) {
                reach = std::max(reach, row->get().value->material().maxVertexOffset());
            }
        }
        return reach;
    }

    /// Updates the proxy's `vertex_reach`; whether it changed.
    bool refreshVertexReach(const RenderProxy &proxy) {
        const u32 slot = proxy.handle.index;
        if (vertex_reach.size() <= slot) {
            vertex_reach.resize(slot + 1, 0.0);
        }
        const f64 reach = materialReach(proxy);
        const bool changed = reach != vertex_reach[slot];
        vertex_reach[slot] = reach;
        return changed;
    }

    static geometry::AxisAlignedBound3d grown(const geometry::AxisAlignedBound3d &bounds, f64 by) {
        if (by == 0.0 || !bounds.valid()) {
            return bounds;
        }
        const Eigen::Vector3d grow = Eigen::Vector3d::Constant(by);
        return {bounds.minVertex() - grow, bounds.maxVertex() + grow};
    }

    /// The bounds the proxy enters the world tree with: its world bounds grown by its vertex reach.
    geometry::AxisAlignedBound3d cullBounds(const RenderProxy &proxy) const {
        return grown(proxy.world_bounds, vertex_reach[proxy.handle.index]);
    }

    /// Builds the tree of the proxy's instances in its space, when it has more than one. Instance bounds grow by the
    /// vertex reach divided by the proxy's smallest scale, so they depend on its transform while the reach is not 0.
    void placeInstances(const RenderProxy &proxy) {
        const u32 slot = proxy.handle.index;
        if (local_trees.size() <= slot) {
            local_trees.resize(slot + 1);
            local_reach.resize(slot + 1);
        }
        if (proxy.instances.size() < 2) {
            local_trees[slot].reset();
            releaseCullRange(slot);
            return;
        }
        constexpr f64 min_scale = 1e-6;
        const f64 growth =
            vertex_reach[slot] / std::max(static_cast<f64>(proxy.transform.scale.cwiseAbs().minCoeff()), min_scale);
        std::vector<CullTree::Entry> entries;
        entries.reserve(proxy.instances.size());
        f64 reach = 0.0;
        for (u32 instance = 0; instance < proxy.instances.size(); ++instance) {
            const geometry::AxisAlignedBound3d bounds =
                grown(computeWorldBounds(proxy.local_bounds, proxy.instances[instance]), growth);
            reach = std::max(reach, bounds.minVertex().cwiseAbs().cwiseMax(bounds.maxVertex().cwiseAbs()).maxCoeff());
            entries.push_back({instance, bounds, cull_drawn | cull_casts});
        }
        if (local_trees[slot] == nullptr) {
            local_trees[slot] = std::make_unique<CullTree>();
        }
        local_trees[slot]->build(entries);
        local_reach[slot] = reach;
        writeCullRange(slot, entries);
    }

    void releaseCullRange(u32 slot) {
        if (slot >= cull_ranges.size() || cull_ranges[slot].capacity == 0) {
            return;
        }
        cull_held -= cull_ranges[slot].capacity;
        freeRange(cull_free, cull_end, cull_ranges[slot].offset, cull_ranges[slot].capacity);
        cull_ranges[slot] = {};
    }

    /// Writes the instances' bounds and rows into the slot's range of the cull tables, which moves only when they
    /// outgrow it. Runs after `writeRows`, whose rows it copies.
    void writeCullRange(u32 slot, const std::vector<CullTree::Entry> &entries) {
        if (cull_ranges.size() <= slot) {
            cull_ranges.resize(slot + 1);
        }
        const auto count = static_cast<u32>(entries.size());
        if (cull_ranges[slot].capacity < count) {
            releaseCullRange(slot);
            cull_ranges[slot] = {allocateRange(cull_free, cull_end, count), count};
            cull_held += count;
            cull_bounds.resize(static_cast<usize>(cull_end) * cull_bounds_fields);
            cull_rows.resize(cull_end);
            if (cull_end > (2 * cull_held) + 1024) {
                compactCullRanges();
            }
        }
        const u32 offset = cull_ranges[slot].offset;
        const std::vector<u32> &rows = proxy_rows[slot];
        for (u32 instance = 0; instance < count; ++instance) {
            writeCullBounds(entries[instance].bounds,
                            cull_bounds.data() + (static_cast<usize>(offset + instance) * cull_bounds_fields));
            cull_rows[offset + instance] = rows[instance];
        }
        instance_tables_stale = true;
    }

    /// Packs the held ranges from 0 in slot order, once the free ones outweigh them.
    void compactCullRanges() {
        std::vector<f32> bounds(static_cast<usize>(cull_held) * cull_bounds_fields);
        std::vector<u32> rows(cull_held);
        u32 at = 0;
        for (RowRange &range : cull_ranges) {
            if (range.capacity == 0) {
                continue;
            }
            std::copy_n(cull_bounds.begin() + (static_cast<std::ptrdiff_t>(range.offset) * cull_bounds_fields),
                        static_cast<usize>(range.capacity) * cull_bounds_fields,
                        bounds.begin() + (static_cast<std::ptrdiff_t>(at) * cull_bounds_fields));
            std::copy_n(cull_rows.begin() + range.offset, range.capacity, rows.begin() + at);
            range.offset = at;
            at += range.capacity;
        }
        cull_bounds.swap(bounds);
        cull_rows.swap(rows);
        cull_free.clear();
        cull_end = at;
    }

    /// The view and the casters of each cascade of the settings.
    u32 cullVolumes() const { return 1 + static_cast<u32>(shadow_tiles.size()); }

    /// A proxy enters the tree unclassed; batching classes it.
    void placeInTree(const RenderProxy &proxy) {
        if (cull_tree.contains(proxy.handle.index)) {
            cull_tree.move(proxy.handle.index, cullBounds(proxy));
        } else {
            cull_tree.insert({proxy.handle.index, cullBounds(proxy), 0});
        }
    }

    /// Rows hold the transform and flags only: geometry, materials and kind data change batches, not rows.
    Result<Unit, std::string> consumeScene() {
        const RenderSceneDelta delta = scene->consumeDelta();
        for (const u32 slot : delta.removed_slots) {
            if (slot < proxy_rows.size()) {
                for (const u32 row : proxy_rows[slot]) {
                    instances.release(row);
                }
                proxy_rows[slot].clear();
            }
            if (slot < local_trees.size()) {
                local_trees[slot].reset();
            }
            releaseCullRange(slot);
            if (cull_tree.contains(slot)) {
                cull_tree.remove(slot);
            }
            for (auto &[kind, entry] : kind_states) {
                entry.state->removeProxy(slot);
            }
            batches_stale = true;
        }
        for (const ProxyUpdate &update : delta.updated) {
            const ConstOptionRef<RenderProxy> proxy = scene->find(update.handle);
            if (!proxy) {
                return Err("scene delta updates a proxy the scene does not hold");
            }
            const u32 slot = update.handle.index;
            const bool flags = hasDirty(update.dirty, ProxyDirty::Flags);
            const bool added = hasDirty(update.dirty, ProxyDirty::Added);
            const bool instances_changed = hasDirty(update.dirty, ProxyDirty::Instances);
            // Batches hold room for every instance, so a changed count changes them.
            const bool count_changed = instances_changed && (slot >= proxy_rows.size() ||
                                                             proxy_rows[slot].size() != proxy->get().instanceCount());
            if (added || count_changed || hasDirty(update.dirty, ProxyDirty::Geometry) ||
                hasDirty(update.dirty, ProxyDirty::Materials) ||
                (flags && (slot >= row_flags.size() || row_flags[slot] != (proxy->get().flags & batch_flags)))) {
                batches_stale = true;
            } else if (hasDirty(update.dirty, ProxyDirty::KindData)) {
                reposed.push_back(update.handle);
            }
            if (added || instances_changed || hasDirty(update.dirty, ProxyDirty::Transform) || flags) {
                writeRows(proxy->get());
            }
            // Before placing: both trees' bounds grow by the reach.
            const bool reach_changed =
                (added || hasDirty(update.dirty, ProxyDirty::Materials)) && refreshVertexReach(proxy->get());
            const bool transformed = hasDirty(update.dirty, ProxyDirty::Transform);
            const bool local_bounds = hasDirty(update.dirty, ProxyDirty::Geometry) ||
                                      hasDirty(update.dirty, ProxyDirty::KindData) || reach_changed ||
                                      (transformed && vertex_reach[slot] != 0.0);
            if (added || instances_changed || local_bounds) {
                placeInstances(proxy->get());
            }
            if (added || instances_changed || local_bounds || transformed) {
                placeInTree(proxy->get());
            }
        }
        return Ok(unit);
    }

    /// The state of `kind`'s frame half, made on first use; a kind without a frame half cannot be drawn.
    Result<KindState *, std::string> kindState(GeometryKindId kind) {
        if (const auto found = kind_states.find(kind); found != kind_states.end()) {
            return Ok(&found->second);
        }
        auto passes = geometryKindPasses(kind->name());
        if (!passes) {
            return Err(std::move(passes).unwrap_err());
        }
        KindState made{passes.unwrap(), passes.unwrap()->makeState()};
        if (made.state == nullptr) {
            return Err("the frame half of geometry kind " + kind->name() + " made no state");
        }
        return Ok(&kind_states.emplace(kind, std::move(made)).first->second);
    }

    Result<GeometryMirror, std::string> mirrorGeometry(const GeometryTable::Row &row) {
        auto kind = kindState(row.value.kind);
        if (!kind) {
            return Err(std::move(kind).unwrap_err());
        }
        auto mirrored = kind.unwrap()->state->mirror(row.value, *this);
        if (!mirrored) {
            return Err("geometry " + row.value.kind->name() + ": " + mirrored.unwrap_err());
        }
        ++telemetry.geometry_uploads;
        return Ok(GeometryMirror{row.handle, row.revision, row.value.writes, row.value.kind, row.value.sections,
                                 std::move(mirrored).unwrap()});
    }

    Result<MaterialMirror, std::string> mirrorMaterial(const MaterialInstanceTable::Row &row) {
        MaterialMirror mirror{row.handle, row.revision, row.value, nullptr, nullptr, nullptr};
        const material::Material &material = row.value->material();
        auto pipeline = colorPipeline(material, staticMeshKind());
        if (!pipeline) {
            return Err(std::move(pipeline).unwrap_err());
        }
        program::ProgramBindingSet set(pipeline.unwrap()->program);
        auto bound = bindMaterial(set, *pipeline.unwrap()->program, *row.value, "", *resources);
        if (!bound) {
            return Err(std::move(bound).unwrap_err());
        }
        auto sealed = sealSet(set, *pipeline.unwrap());
        if (!sealed) {
            return Err(std::move(sealed).unwrap_err());
        }
        mirror.pipeline = pipeline.unwrap();
        mirror.set = std::move(sealed).unwrap();
        if (castsDepth(material.blend())) {
            // Only the prepass discards; forward tests EQUAL against its depth and so shades the kept pixels only.
            auto raster = rasterPipeline(material, staticMeshKind(), ScenePass::Depth);
            if (!raster) {
                return Err(std::move(raster).unwrap_err());
            }
            // Prepared with the depth one, so a surface's first section adds no pipeline to a running frame.
            auto shadow = rasterPipeline(material, staticMeshKind(), ScenePass::Shadow);
            if (!shadow) {
                return Err(std::move(shadow).unwrap_err());
            }
            const program::ProgramExecutable &program = *raster.unwrap()->program;
            program::ProgramBindingSet raster_set(raster.unwrap()->program);
            auto material_bound = bindMaterial(raster_set, program, *row.value, "", *resources);
            if (!material_bound) {
                return Err(std::move(material_bound).unwrap_err());
            }
            if (material.blend() == material::MaterialBlend::Masked) {
                auto mask_bound = bindOpacityMask(raster_set, program, *material.opacityMask(), *resources);
                if (!mask_bound) {
                    return Err("material " + row.value->id().string() + ": " + mask_bound.unwrap_err());
                }
            }
            auto raster_sealed = sealSet(raster_set, *raster.unwrap());
            if (!raster_sealed) {
                return Err(std::move(raster_sealed).unwrap_err());
            }
            mirror.raster = std::move(raster_sealed).unwrap();
        }
        ++telemetry.material_set_builds;
        return Ok(std::move(mirror));
    }

    /// Sets `changed` when it drops or rebuilds a mirror.
    template <typename Mirror, typename Table, typename Build>
    static Result<Unit, std::string> synchronize(std::vector<Option<Mirror>> &mirror, const Table &table, bool &changed,
                                                 Build &&build) {
        mirror.resize(std::max(mirror.size(), table.slotCapacity()));
        for (Option<Mirror> &entry : mirror) {
            if (entry && !table.contains(entry->handle)) {
                entry.reset();
                changed = true;
            }
        }
        for (const auto &row : table.rows()) {
            Option<Mirror> &entry = mirror[row.handle.index];
            if (entry && entry->revision == row.revision) {
                continue;
            }
            auto built = build(row);
            if (!built) {
                return Err(std::move(built).unwrap_err());
            }
            entry = std::move(built).unwrap();
            changed = true;
        }
        return Ok(unit);
    }

    /// Runs after `synchronize`, so every row has a mirror and only rows written since then differ in writes.
    Result<Unit, std::string> writeDynamicGeometry() {
        for (const GeometryTable::Row &row : geometry->rows()) {
            GeometryMirror &mirror = *geometry_mirror[row.handle.index];
            if (mirror.writes == row.value.writes) {
                continue;
            }
            auto written = mirror.row->write(row.value);
            if (!written) {
                return Err("geometry " + mirror.kind->name() + ": " + written.unwrap_err());
            }
            mirror.writes = row.value.writes;
            ++telemetry.geometry_writes;
            telemetry.geometry_write_bytes += written.unwrap();
        }
        return Ok(unit);
    }

    Result<Unit, std::string> synchronizeTables() {
        auto geometry_synced = synchronize(geometry_mirror, *geometry, batches_stale,
                                           [this](const GeometryTable::Row &row) { return mirrorGeometry(row); });
        if (!geometry_synced) {
            return geometry_synced;
        }
        auto written = writeDynamicGeometry();
        if (!written) {
            return written;
        }
        auto materials_synced =
            synchronize(material_mirror, *materials, batches_stale, [this](const MaterialInstanceTable::Row &row) {
                const Option<MaterialMirror> &previous = material_mirror[row.handle.index];
                const f64 offset = row.value->material().maxVertexOffset();
                if (previous ? previous->instance->material().maxVertexOffset() != offset : offset != 0.0) {
                    vertex_reach_stale = true;
                }
                return mirrorMaterial(row);
            });
        if (!materials_synced) {
            return materials_synced;
        }
        if (vertex_reach_stale) {
            vertex_reach_stale = false;
            for (const RenderProxy &proxy : scene->proxies()) {
                if (refreshVertexReach(proxy)) {
                    placeInstances(proxy);
                    placeInTree(proxy);
                }
            }
        }
        return Ok(unit);
    }

    Result<Unit, std::string> updateFrameValues(const FrameInputs &inputs) {
        const FrameView &view = inputs.view;
        const FrameLighting &lighting = inputs.lighting;
        auto fitted = fitCascades(view, lighting.direction, shadow_settings, lighting.shadows);
        if (!fitted) {
            return Err(std::move(fitted).unwrap_err());
        }
        cascades = std::move(fitted).unwrap();
        auto [high, low] = splitHighLow(view.position);
        std::vector<f64> camera_wrapped(4, 0.0);
        for (Eigen::Index axis = 0; axis < 3; ++axis) {
            camera_wrapped[static_cast<usize>(axis)] = wrapPeriod(view.position[axis], space_period);
        }
        auto view_set = setStruct(*graph,
                                  {graphPass(ScenePass::Shadow), graphPass(ScenePass::Depth),
                                   graphPass(ScenePass::Forward), graphPass(ScenePass::Translucent)},
                                  "view",
                                  {{"view_projection", rowMajor(view.jitteredViewProjection())},
                                   {"camera_high", high},
                                   {"camera_low", low},
                                   {"time", {wrapPeriod(view.seconds, time_period), 0.0, 0.0, 0.0}},
                                   {"camera_wrapped", std::move(camera_wrapped)},
                                   {"previous_view_projection", rowMajor(inputs.previous.view_projection)},
                                   // In f64 before rounding, since planet-scale positions differ by meters.
                                   {"camera_motion", xyz0((view.position - inputs.previous.position).cast<f32>())},
                                   {"texture_bias", {static_cast<f64>(view.texture_bias)}}});
        if (!view_set) {
            return view_set;
        }
        const bool sky_cube = sky_light && lighting.sky.cube_map.valid();
        const TextureCubeMap &sky = sky_cube ? lighting.sky.cube_map : black_sky;
        auto provided = graph->provide(environment, sky);
        if (!provided) {
            return provided;
        }
        const SkyLightValues sky_values = skyLightValues(sky, sky_cube ? lighting.sky_light : 0.0F);
        auto projection = sky_light ? setStruct(*graph, {irradiance_pass}, "constants", sky_values.projection)
                                    : graph->provide(sky_irradiance, black_irradiance);
        if (!projection) {
            return projection;
        }
        const Eigen::Vector3d sun = lighting.direction.cast<f64>().normalized();
        return setStruct(*graph, {graphPass(ScenePass::Forward), graphPass(ScenePass::Translucent)}, "lighting",
                         {{"direction", xyz0(sun)},
                          {"radiance", xyz0(inputs.surface_radiance)},
                          {"ambient", xyz0(lighting.ambient)},
                          {"environment", sky_values.environment}});
    }

    /// Runs after collectDraws, whose casters fix the cascades' near planes.
    Result<Unit, std::string> updateShadowValues(const FrameShadows &shadows) {
        return setStruct(
            *graph, {graphPass(ScenePass::Shadow), graphPass(ScenePass::Forward), graphPass(ScenePass::Translucent)},
            "shadows", shadowFields(cascades, shadow_atlas, shadow_settings.resolution, shadows));
    }

    /// Makes the pass's row lists hold `count` rows, replacing the buffer with one at least twice as large when they do
    /// not; the sets of the old buffer go with it. Lists the cull writes on the device are only sized.
    Result<Unit, std::string> sizeRows(PassRows &rows, usize count, bool on_device = false) {
        if (count == 0 || ((rows.buffer != nullptr || on_device) && rows.rows.size() >= count)) {
            return Ok(unit);
        }
        rows.rows.assign(std::max(count, rows.rows.size() * 2), 0);
        if (on_device) {
            return Ok(unit);
        }
        auto buffer = backend::upload(rows.rows, vertex_buffer_usage);
        if (!buffer) {
            return Err("instance row lists: " + buffer.unwrap_err());
        }
        rows.buffer = std::move(buffer).unwrap();
        rows.uploaded = rows.rows;
        rows.sets.clear();
        return Ok(unit);
    }

    static u32 allocateRows(PassRows &rows, u32 capacity) {
        return allocateRange(rows.free_ranges, rows.end, capacity);
    }

    static void freeRows(PassRows &rows, RowRange range) {
        freeRange(rows.free_ranges, rows.end, range.offset, range.capacity);
    }

    /// Gives each batch of `keyed` the offset of a range of the pass's row lists that holds its room: the range it held
    /// when that still does, else a new one with room to grow, so members joining and leaving rarely move it. Ranges of
    /// batches that are gone are freed; once the ranges span over twice the rows they hold, every batch is placed anew.
    void placeBatches(PassRows &rows, const OrderedSections &keyed) {
        const auto capacityFor = [](u32 room) { return std::max(room + (room / 2), 4U); };
        const u64 build = ++rows.placements;
        // Ranges that still hold their batch are stamped first, so the sweep frees every other range before new ones
        // are allocated from the space it returns.
        std::vector<RowRange *> placed(keyed.size(), nullptr);
        for (usize at = 0; at < keyed.size(); ++at) {
            auto found = rows.ranges.find(keyed[at]->first);
            if (found != rows.ranges.end() && found->second.capacity >= rows.batches[keyed[at]->second].room) {
                found->second.placed = build;
                placed[at] = &found->second;
            }
        }
        for (auto range = rows.ranges.begin(); range != rows.ranges.end();) {
            if (range->second.placed == build) {
                ++range;
                continue;
            }
            freeRows(rows, range->second);
            range = rows.ranges.erase(range);
        }
        u64 held = 0;
        for (usize at = 0; at < keyed.size(); ++at) {
            Batch &batch = rows.batches[keyed[at]->second];
            if (placed[at] == nullptr) {
                const u32 capacity = capacityFor(batch.room);
                placed[at] =
                    &rows.ranges.emplace(keyed[at]->first, RowRange{allocateRows(rows, capacity), capacity, build})
                         .first->second;
            }
            batch.offset = placed[at]->offset;
            held += placed[at]->capacity;
        }
        if (rows.end > (2 * held) + 1024) {
            rows.free_ranges.clear();
            rows.end = 0;
            for (usize at = 0; at < keyed.size(); ++at) {
                Batch &batch = rows.batches[keyed[at]->second];
                placed[at]->capacity = capacityFor(batch.room);
                placed[at]->offset = allocateRows(rows, placed[at]->capacity);
                batch.offset = placed[at]->offset;
            }
        }
    }

    /// Who draws together: every visible proxy's sections join the batch of their section key in each pass they draw
    /// in, or the translucent members. The shadow, depth and forward batches draw whatever the view, with an instance
    /// count of 0 when none of their members is visible, so their draws keep their structure until membership changes.
    Result<Unit, std::string> buildBatches() {
        std::array<KeyedSections, scene_pass_count> keyed;
        for (const ScenePass pass : {ScenePass::Shadow, ScenePass::Depth, ScenePass::Forward}) {
            keyed[index(pass)].reserve(pass_rows[index(pass)].ranges.size());
        }
        for (PassRows &rows : pass_rows) {
            rows.batches.clear();
        }
        translucent.clear();
        drawn_proxies = 0;
        // Memberships keyed by slot and cull volume, naming batches by their index before ordering.
        std::vector<std::pair<u32, Membership>> joined;
        const u32 volumes = cullVolumes();
        translucent_room = 0;
        const auto add = [&](ScenePass pass, const Draw &draw, const PreparedPipeline *seal, const RenderProxy &member,
                             u32 cascade) {
            const u32 proxy = member.handle.index;
            std::vector<Batch> &batches = pass_rows[index(pass)].batches;
            const auto inserted = keyed[index(pass)].try_emplace(SectionOrder::key(draw), batches.size());
            if (inserted.second) {
                batches.push_back({draw, seal, 0, 0, 0, 0, cascade});
            }
            ++batches[inserted.first->second].members;
            batches[inserted.first->second].room += member.instanceCount();
            const u32 volume = pass == ScenePass::Shadow ? 1 + cascade : 0;
            joined.push_back({(proxy * volumes) + volume,
                              {static_cast<u32>(index(pass)), static_cast<u32>(inserted.first->second)}});
        };
        const auto classify = [&](u32 slot, u8 classes) {
            if (cull_tree.classes(slot) != classes) {
                cull_tree.setClasses(slot, classes);
            }
        };
        batched_geometry_sets.assign(cull_tree.capacity(), nullptr);
        for (const RenderProxy &proxy : scene->proxies()) {
            const u32 slot = proxy.handle.index;
            if (!cull_tree.contains(slot)) {
                return Err("render proxy has no cull bounds; the scene delta was consumed elsewhere");
            }
            if (!hasFlags(proxy.flags, ProxyFlags::Visible)) {
                classify(slot, 0);
                continue;
            }
            if (slot >= proxy_rows.size() || proxy_rows[slot].size() != proxy.instanceCount()) {
                return Err("render proxy has no instance rows; the scene delta was consumed elsewhere");
            }
            if (!geometry->contains(proxy.geometry)) {
                return Err("render proxy references a geometry that is not in the geometry table");
            }
            const GeometryMirror &mesh = *geometry_mirror[proxy.geometry.index];
            if (mesh.sections.size() != proxy.sections.count) {
                return Err("render proxy section count differs from its geometry's sections");
            }
            auto seal = depthPipeline(mesh.kind);
            if (!seal) {
                return Err(std::move(seal).unwrap_err());
            }
            auto found_set = mesh.row->geometrySet(proxy, *this);
            if (!found_set) {
                return Err(std::move(found_set).unwrap_err());
            }
            const program::ProgramSealedBindingSet *geometry_set = found_set.unwrap()->get();
            batched_geometry_sets[slot] = geometry_set;
            const program::ProgramSealedBindingSet *surface_data = mesh.row->surfaceData().get();
            section_materials.clear();
            bool has_opaque_section = false;
            for (u32 section = 0; section < proxy.sections.count; ++section) {
                const MaterialInstanceHandle handle = *scene->sectionMaterial(proxy.handle, section);
                if (!materials->contains(handle)) {
                    return Err("render proxy section references a material instance that is not in the table");
                }
                MaterialMirror &material = *material_mirror[handle.index];
                section_materials.push_back(&material);
                has_opaque_section |= colorPass(material.instance->material().blend()).pass == ScenePass::Forward;
            }
            // Blended sections cast no shadow, so they must not pull the cascades' near planes either.
            const bool casts = hasFlags(proxy.flags, ProxyFlags::CastShadow) && has_opaque_section;
            classify(slot, casts ? cull_drawn | cull_casts : cull_drawn);
            ++drawn_proxies;
            for (u32 section = 0; section < proxy.sections.count; ++section) {
                MaterialMirror &material = *section_materials[section];
                const program::ProgramIndexedDraw indexed = mesh.row->draw(mesh.sections[section]);
                const std::string *group = &material.instance->id().string();
                if (colorPass(material.instance->material().blend()).pass == ScenePass::Translucent) {
                    auto blended = sectionPipeline(material, mesh.kind, ScenePass::Translucent);
                    if (!blended) {
                        return Err(std::move(blended).unwrap_err());
                    }
                    joined.push_back(
                        {slot * volumes,
                         {static_cast<u32>(index(ScenePass::Translucent)), static_cast<u32>(translucent.size())}});
                    translucent_room += proxy.instanceCount();
                    translucent.push_back({{blended.unwrap(), material.set.get(), geometry_set, nullptr, surface_data,
                                            indexed, group, nullptr, 0.0, (static_cast<u64>(slot) << 32U) | section},
                                           seal.unwrap(),
                                           slot});
                    continue;
                }
                if (casts) {
                    // The raster set is sealed for the depth pipeline of the material's flavor; the shadow Program of
                    // that flavor reads the same endpoints, so it serves that pipeline too.
                    auto shadow = sectionPipeline(material, mesh.kind, ScenePass::Shadow);
                    if (!shadow) {
                        return Err(std::move(shadow).unwrap_err());
                    }
                    for (u32 cascade = 0; cascade < shadow_tiles.size(); ++cascade) {
                        add(ScenePass::Shadow,
                            {shadow.unwrap(), material.raster.get(), geometry_set, nullptr, nullptr, indexed, nullptr,
                             &shadow_tiles[cascade]},
                            seal.unwrap(), proxy, cascade);
                    }
                }
                auto depth = sectionPipeline(material, mesh.kind, ScenePass::Depth);
                if (!depth) {
                    return Err(std::move(depth).unwrap_err());
                }
                auto forward = sectionPipeline(material, mesh.kind, ScenePass::Forward);
                if (!forward) {
                    return Err(std::move(forward).unwrap_err());
                }
                add(ScenePass::Depth, {depth.unwrap(), material.raster.get(), geometry_set, nullptr, nullptr, indexed},
                    seal.unwrap(), proxy, 0);
                add(ScenePass::Forward,
                    {forward.unwrap(), material.set.get(), geometry_set, nullptr, surface_data, indexed, group},
                    seal.unwrap(), proxy, 0);
            }
        }
        std::array<std::vector<u32>, scene_pass_count> order_of;
        for (const ScenePass pass : {ScenePass::Shadow, ScenePass::Depth, ScenePass::Forward}) {
            PassRows &rows = pass_rows[index(pass)];
            std::vector<Batch> ordered;
            ordered.reserve(rows.batches.size());
            order_of[index(pass)].resize(rows.batches.size());
            OrderedSections sections;
            sections.reserve(keyed[index(pass)].size());
            for (const auto &entry : keyed[index(pass)]) {
                sections.push_back(&entry);
            }
            std::sort(sections.begin(), sections.end(),
                      [](const auto *left, const auto *right) { return left->first < right->first; });
            placeBatches(rows, sections);
            for (const auto *entry : sections) {
                Batch &batch = rows.batches[entry->second];
                order_of[index(pass)][entry->second] = static_cast<u32>(ordered.size());
                ordered.push_back(std::move(batch));
            }
            rows.batches.swap(ordered);
            auto sized = sizeRows(rows, rows.end, device_cull);
            if (!sized) {
                return sized;
            }
        }
        membership_begin.assign((static_cast<usize>(cull_tree.capacity()) * volumes) + 1, 0);
        for (const auto &entry : joined) {
            ++membership_begin[entry.first + 1];
        }
        for (usize key = 1; key < membership_begin.size(); ++key) {
            membership_begin[key] += membership_begin[key - 1];
        }
        memberships.resize(joined.size());
        std::vector<u32> cursor(membership_begin.begin(), membership_begin.end() - 1);
        for (auto &[key, membership] : joined) {
            if (membership.pass != index(ScenePass::Translucent)) {
                membership.index = order_of[membership.pass][membership.index];
            }
            memberships[cursor[key]++] = membership;
        }
        auto sized = sizeRows(pass_rows[index(ScenePass::Translucent)], translucent_room);
        if (!sized) {
            return sized;
        }
        buildCullTables();
        batches_stale = false;
        ++telemetry.batch_builds;
        return Ok(unit);
    }

    void buildCullTables() {
        u32 batches = 0;
        u32 rows = 0;
        batch_rows.clear();
        batch_records.clear();
        for (const ScenePass pass : {ScenePass::Shadow, ScenePass::Depth, ScenePass::Forward}) {
            const PassRows &pass_list = pass_rows[index(pass)];
            batch_base[index(pass)] = batches;
            row_base[index(pass)] = rows;
            for (const Batch &batch : pass_list.batches) {
                const program::ProgramIndexedDraw &indexed = batch.draw.indexed;
                batch_rows.push_back(rows + batch.offset);
                batch_records.push_back({indexed.index.index_count, 0,
                                         static_cast<u32>(indexed.first_index_byte_offset / sizeof(u32)),
                                         indexed.base_vertex, batch.offset});
            }
            batches += static_cast<u32>(pass_list.batches.size());
            rows += static_cast<u32>(pass_list.rows.size());
        }
        culled_rows.assign(rows, 0);
        cull_begin.assign(membership_begin.size(), 0);
        cull_batches.clear();
        for (usize key = 0; key + 1 < membership_begin.size(); ++key) {
            cull_begin[key] = static_cast<u32>(cull_batches.size());
            for (u32 member = membership_begin[key]; member < membership_begin[key + 1]; ++member) {
                const Membership &membership = memberships[member];
                if (membership.pass != index(ScenePass::Translucent)) {
                    cull_batches.push_back(batch_base[membership.pass] + membership.index);
                }
            }
        }
        cull_begin.back() = static_cast<u32>(cull_batches.size());
        structure_current = {};
        batch_tables_stale = true;
    }

    /// The set of the instances `seal`'s kind draws from the pass's row lists. A draw selects its range of them with
    /// `first_instance`, which offsets the instance-rate `row` attribute, so draws of one kind bind one set and the
    /// pass table merges adjacent draws of one geometry into one draw stream.
    Result<const program::ProgramSealedBindingSet *, std::string> instanceSet(PassRows &rows,
                                                                              const PreparedPipeline &seal) {
        CachedSet &cached = rows.sets[&seal];
        cached.used = true;
        if (cached.set != nullptr) {
            return Ok(cached.set.get());
        }
        program::ProgramBindingSet set(seal.program);
        auto bound = bindInstances(set, "", instances, rows.buffer, rows.base);
        if (!bound) {
            return Err(std::move(bound).unwrap_err());
        }
        auto sealed = sealSet(set, seal);
        if (!sealed) {
            return Err(std::move(sealed).unwrap_err());
        }
        cached.set = std::move(sealed).unwrap();
        ++telemetry.instance_set_builds;
        return Ok(cached.set.get());
    }

    /// Uploads the runs of the row lists that differ from what the buffer holds, in one write. Runs closer than
    /// `row_upload_gap` rows merge, so the regions stay few where the batches' visible rows lie close together.
    Result<Unit, std::string> uploadRows(PassRows &rows) {
        constexpr usize row_upload_gap = 256;
        const usize count = rows.rows.size();
        row_writes.clear();
        usize at = 0;
        while (true) {
            const auto changed = std::mismatch(rows.rows.begin() + static_cast<std::ptrdiff_t>(at), rows.rows.end(),
                                               rows.uploaded.begin() + static_cast<std::ptrdiff_t>(at))
                                     .first;
            const auto begin = static_cast<usize>(changed - rows.rows.begin());
            if (begin == count) {
                break;
            }
            usize end = begin + 1;
            for (usize row = end; row < count && row - end < row_upload_gap; ++row) {
                if (rows.rows[row] != rows.uploaded[row]) {
                    end = row + 1;
                }
            }
            std::copy(rows.rows.begin() + static_cast<std::ptrdiff_t>(begin),
                      rows.rows.begin() + static_cast<std::ptrdiff_t>(end),
                      rows.uploaded.begin() + static_cast<std::ptrdiff_t>(begin));
            row_writes.push_back({begin * sizeof(u32), rows.rows.data() + begin, (end - begin) * sizeof(u32)});
            at = end;
        }
        return rows.buffer->write(row_writes);
    }

    /// The translucent members of the proxy at `slot` that the view sees, at each visible instance's distance; a proxy
    /// of many instances culls them in its tree against the view. `count_culled` counts the instances that culls in
    /// `view_culled_instances`, for proxies the instance cull does not test.
    Result<Unit, std::string> collectTranslucent(u32 slot, const CullTree *local, const FrameView &view,
                                                 bool count_culled) {
        const usize key = static_cast<usize>(slot) * cullVolumes();
        const auto first =
            std::find_if(memberships.begin() + membership_begin[key], memberships.begin() + membership_begin[key + 1],
                         [](const Membership &member) { return member.pass == index(ScenePass::Translucent); });
        if (first == memberships.begin() + membership_begin[key + 1]) {
            return Ok(unit);
        }
        const std::vector<u32> &rows = proxy_rows[slot];
        if (local == nullptr) {
            const f64 distance = (cull_tree.bounds(slot).center() - view.position).squaredNorm();
            for (auto member = first; member != memberships.begin() + membership_begin[key + 1]; ++member) {
                if (member->pass == index(ScenePass::Translucent)) {
                    visible_translucent.push_back({&translucent[member->index], distance, rows[0]});
                }
            }
            return Ok(unit);
        }
        const ProxyTransform &transform = proxy_transforms[slot];
        const std::vector<CullVolume> volume{localVolume(cull_volumes[0], transform, local_reach[slot])};
        CullLists visible;
        auto culled = local->cull(volume, visible);
        if (!culled) {
            return Err(std::move(culled).unwrap_err());
        }
        if (count_culled) {
            telemetry.view_culled_instances += local->size() - visible[0].size();
        }
        const BoundsPlacement placement(transform);
        for (auto member = first; member != memberships.begin() + membership_begin[key + 1]; ++member) {
            if (member->pass != index(ScenePass::Translucent)) {
                continue;
            }
            for (const u32 instance : visible[0]) {
                visible_translucent.push_back(
                    {&translucent[member->index],
                     (placement.place(local->bounds(instance)).center() - view.position).squaredNorm(),
                     rows[instance]});
            }
        }
        return Ok(unit);
    }

    /// The host table of `tensor`, as 4-byte elements.
    std::pair<const void *, usize> cullTable(CullTensor tensor) const {
        switch (tensor) {
        case CullTensor::Items:
            return {cull_items.data(), cull_items.size()};
        case CullTensor::ItemPrefix:
            return {item_prefix.data(), item_prefix.size()};
        case CullTensor::Transforms:
            return {item_transforms.data(), item_transforms.size()};
        case CullTensor::Planes:
            return {cull_planes.data(), cull_planes.size()};
        case CullTensor::Bounds:
            return {cull_bounds.data(), cull_bounds.size()};
        case CullTensor::InstanceRows:
            return {cull_rows.data(), cull_rows.size()};
        case CullTensor::MembershipBegin:
            return {cull_begin.data(), cull_begin.size()};
        case CullTensor::MembershipBatches:
            return {cull_batches.data(), cull_batches.size()};
        case CullTensor::BatchOffsets:
            return {batch_rows.data(), batch_rows.size()};
        case CullTensor::Records:
            return {batch_records.data(), batch_records.size() * record_fields};
        case CullTensor::Rows:
            return {culled_rows.data(), culled_rows.size()};
        case CullTensor::ItemViews:
            return {item_views.data(), item_views.size()};
        }
        return {nullptr, 0};
    }

    /// The cull's values for a frame of `total` instances.
    std::array<std::pair<const char *, u32>, 6> cullValues(u32 total) const {
        const auto items = static_cast<u32>(item_prefix.size());
        const auto batches = static_cast<u32>(batch_records.size());
        return {{{"item_count", items},
                 {"total", total},
                 {"volumes", cullVolumes()},
                 {"batches", batches},
                 {"reset_groups", cullGroups(std::max(batches, items))},
                 {"groups", cullGroups(total)}}};
    }

    /// Binds the frame's cull tables and runs the instance cull on the host over the items' `total` instances.
    Result<Unit, std::string> runCull(u32 total) {
        // The cull runs with an item, so a batch and its row, and only the instance tables can be empty.
        cull_rows.resize(std::max<usize>(cull_rows.size(), 1));
        cull_bounds.resize(std::max<usize>(cull_bounds.size(), cull_bounds_fields));
        program::ProgramBindingSet &bindings = *cull_bindings;
        // The first frame binds every parameter; later frames update them, as their storage may move.
        const bool first = !cull_bound;
        const auto put = [&](const char *name, const auto &value) {
            return first ? bindings.bind(name, value) : bindings.update(name, value);
        };
        const auto failed = [&](std::string error) -> Result<Unit, std::string> {
            // A frame that fails leaves the set partly bound, so the next binds anew.
            cull_bindings = std::make_unique<program::ProgramBindingSet>(cull_program);
            cull_bound = false;
            return Err("instance cull: " + std::move(error));
        };
        for (usize tensor = 0; tensor < cull_tensor_count; ++tensor) {
            const CullTensorLayout &layout = cull_tensors[tensor];
            const auto [data, elements] = cullTable(static_cast<CullTensor>(tensor));
            std::vector<u64> shape = cullShape(static_cast<CullTensor>(tensor), elements);
            const auto row_bytes = static_cast<i64>(std::max<u32>(layout.fields, 1) * sizeof(u32));
            std::vector<i64> strides =
                layout.fields == 0 ? std::vector<i64>{row_bytes} : std::vector<i64>{row_bytes, sizeof(u32)};
            const usize bytes = shape[0] * static_cast<usize>(row_bytes);
            auto bound =
                put(layout.name, program::ProgramTensorView::host(data, layout.dtype, layout.access, std::move(shape),
                                                                  std::move(strides), bytes));
            if (!bound) {
                return failed(std::move(bound).unwrap_err());
            }
        }
        for (const auto &[name, value] : cullValues(total)) {
            auto bound = put(name, value);
            if (!bound) {
                return failed(std::move(bound).unwrap_err());
            }
        }
        cull_bound = true;
        program::ProgramInvocation invocation(bindings);
        auto called = invocation.call(*cull_schedule);
        if (!called) {
            return Err("instance cull: " + called.unwrap_err());
        }
        return called.unwrap().wait();
    }

    /// Makes the device table of `tensor` hold `elements`, writing them from `data` unless it is null. A table that
    /// outgrows its buffer moves to one at least twice as large, which the cull pass then binds.
    Result<Unit, std::string> stageTable(CullTensor tensor, const void *data, usize elements) {
        const CullTensorLayout &layout = cullLayout(tensor);
        std::shared_ptr<backend::DeviceBuffer> &buffer = cull_buffers[static_cast<usize>(tensor)];
        const usize bytes = std::max<usize>(elements, std::max<u32>(layout.fields, 1)) * sizeof(u32);
        if (buffer->byteSize() < bytes) {
            auto created = backend::DeviceBuffer::create(std::max(bytes, buffer->byteSize() * 2), layout.usage);
            if (!created) {
                return Err(std::string("instance cull ") + layout.name + ": " + created.unwrap_err());
            }
            buffer = std::move(created).unwrap();
            auto bound =
                graph->setBuffer(cull_pass, layout.name,
                                 backend::table(buffer, layout.dtype,
                                                cullShape(tensor, buffer->byteSize() / sizeof(u32)), 0, layout.access));
            if (!bound) {
                return bound;
            }
        }
        if (data == nullptr || elements == 0) {
            return Ok(unit);
        }
        return buffer->write(0, data, elements * sizeof(u32));
    }

    /// Brings the device tables up to date for the frame's cull pass over the items' `total` instances, and points
    /// the opaque passes' row lists at their ranges of its rows.
    Result<Unit, std::string> stageCull(u32 total) {
        for (usize index = 0; index < cull_tensor_count; ++index) {
            const auto tensor = static_cast<CullTensor>(index);
            bool upload = false;
            switch (tensor) {
            case CullTensor::Items:
            case CullTensor::ItemPrefix:
            case CullTensor::Transforms:
            case CullTensor::Planes:
                upload = true;
                break;
            case CullTensor::Bounds:
            case CullTensor::InstanceRows:
                upload = instance_tables_stale;
                break;
            case CullTensor::MembershipBegin:
            case CullTensor::MembershipBatches:
            case CullTensor::BatchOffsets:
            case CullTensor::Records:
                upload = batch_tables_stale;
                break;
            case CullTensor::Rows:
            case CullTensor::ItemViews:
                break;
            }
            const auto [data, elements] = cullTable(tensor);
            auto staged = stageTable(tensor, upload ? data : nullptr, elements);
            if (!staged) {
                return staged;
            }
        }
        instance_tables_stale = false;
        batch_tables_stale = false;
        for (const auto &[name, value] : cullValues(total)) {
            auto set = graph->setValue(cull_pass, name, &value, sizeof(value));
            if (!set) {
                return set;
            }
        }
        const std::shared_ptr<backend::DeviceBuffer> &rows = cull_buffers[static_cast<usize>(CullTensor::Rows)];
        for (const ScenePass pass : {ScenePass::Shadow, ScenePass::Depth, ScenePass::Forward}) {
            PassRows &lists = pass_rows[index(pass)];
            if (lists.buffer != rows || lists.base != row_base[index(pass)]) {
                lists.buffer = rows;
                lists.base = row_base[index(pass)];
                lists.sets.clear();
                structure_current[index(pass)] = false;
            }
        }
        return Ok(unit);
    }

    /// Culls the proxies against the view and the casters of each cascade in one walk of the cull tree; the instance
    /// cull then tests the instances of proxies with many against the volumes that see the proxy, and writes the
    /// visible rows of each batch of the opaque passes at the start of its range and their count, so the frame costs
    /// in what is visible rather than in what is batched. Translucent members visible in the view draw back to front,
    /// one draw per run of equal sections, so that pass's structure follows the view.
    Result<Unit, std::string> collectDraws(const FrameView &view) {
        for (std::vector<Draw> &pass_draws : collected) {
            pass_draws.clear();
        }
        cull_volumes.clear();
        cull_volumes.push_back(
            {geometry::Frustum3d::fromViewProjection(view.viewProjection().cast<f64>()).translated(view.position),
             cull_drawn});
        // Casters outside the view still shadow what it sees.
        for (const ShadowCascade &cascade : cascades.cascades) {
            cull_volumes.push_back(cascades.casterVolume(cascade, cull_casts));
        }
        for (std::vector<u32> &list : visible_lists) {
            list.clear();
        }
        auto culled = cull_tree.cull(cull_volumes, visible_lists);
        if (!culled) {
            return Err(std::move(culled).unwrap_err());
        }
        const u32 volumes = cullVolumes();
        visible_translucent.clear();
        slot_volumes.resize(cull_tree.capacity());
        visible_slots.clear();
        for (usize volume = 0; volume < cull_volumes.size(); ++volume) {
            for (const u32 slot : visible_lists[volume]) {
                if (slot_volumes[slot] == 0) {
                    visible_slots.push_back(slot);
                }
                slot_volumes[slot] |= static_cast<u8>(1U << volume);
                // The proxy's bounds rather than its visible instances', which only the cull sees: the near plane
                // may move further toward the light than they need, never short of them.
                if (volume > 0) {
                    cascades.includeCaster(volume - 1, cull_tree.bounds(slot));
                }
            }
        }
        // An item per visible proxy that joins a batch of the opaque passes in a volume that sees it: a proxy of one
        // instance is accepted in those volumes, and one of many is tested instance by instance.
        cull_items.clear();
        item_prefix.clear();
        item_transforms.clear();
        u32 total = 0;
        for (const u32 slot : visible_slots) {
            const u32 seen = slot_volumes[slot];
            slot_volumes[slot] = 0;
            u32 mask = 0;
            for (u32 volume = 0; volume < cull_volumes.size(); ++volume) {
                const usize key = (static_cast<usize>(slot) * volumes) + volume;
                if ((seen & (1U << volume)) != 0 && cull_begin[key] != cull_begin[key + 1]) {
                    mask |= 1U << volume;
                }
            }
            const CullTree *local = slot < local_trees.size() ? local_trees[slot].get() : nullptr;
            if ((seen & 1U) != 0) {
                auto blended = collectTranslucent(slot, local, view, (mask & 1U) == 0);
                if (!blended) {
                    return blended;
                }
            }
            if (mask == 0) {
                continue;
            }
            item_prefix.push_back(total);
            if (local == nullptr) {
                cull_items.insert(cull_items.end(), {proxy_rows[slot][0], 1, mask | cull_accept, slot});
                item_transforms.resize(item_transforms.size() + cull_transform_fields);
                ++total;
                continue;
            }
            cull_items.insert(cull_items.end(), {cull_ranges[slot].offset, local->size(), mask, slot});
            const ProxyTransform &transform = proxy_transforms[slot];
            const Eigen::Matrix3f linear = transform.rotation.toRotationMatrix() * transform.scale.asDiagonal();
            const Eigen::Vector3d offset = transform.translation - view.position;
            for (Eigen::Index row = 0; row < 3; ++row) {
                item_transforms.insert(item_transforms.end(), {linear(row, 0), linear(row, 1), linear(row, 2)});
            }
            item_transforms.insert(item_transforms.end(), {static_cast<f32>(offset.x()), static_cast<f32>(offset.y()),
                                                           static_cast<f32>(offset.z())});
            total += local->size();
        }
        // Planes relative to the camera, as the items' translations are, and of unit normals.
        cull_planes.clear();
        for (const CullVolume &volume : cull_volumes) {
            for (const geometry::PlaneSurface3d &plane : volume.frustum.planes) {
                const f64 length = plane.normal.norm();
                const f64 scale = length > 0.0 ? 1.0 / length : 1.0;
                const Eigen::Vector3d normal = plane.normal * scale;
                const f64 distance = (plane.distance - plane.normal.dot(view.position)) * scale;
                cull_planes.insert(cull_planes.end(), {static_cast<f32>(normal.x()), static_cast<f32>(normal.y()),
                                                       static_cast<f32>(normal.z()), static_cast<f32>(distance)});
            }
        }
        item_views.resize(item_prefix.size());
        if (device_cull) {
            auto staged = stageCull(total);
            if (!staged) {
                return staged;
            }
            cull_unsettled = true;
            device_draws.fill(none);
        } else {
            auto culled_instances = cullOnHost(total);
            if (!culled_instances) {
                return culled_instances;
            }
        }
        telemetry.view_culled_proxies += drawn_proxies - visible_lists[0].size();
        for (const ScenePass pass : {ScenePass::Shadow, ScenePass::Depth, ScenePass::Forward}) {
            auto drawn = drawBatches(pass);
            if (!drawn) {
                return drawn;
            }
        }
        std::sort(visible_translucent.begin(), visible_translucent.end(),
                  [](const VisibleTranslucent &left, const VisibleTranslucent &right) {
                      return std::make_tuple(-left.distance, left.member->draw.sequence, left.row) <
                             std::make_tuple(-right.distance, right.member->draw.sequence, right.row);
                  });
        PassRows &blended = pass_rows[index(ScenePass::Translucent)];
        std::vector<Draw> &runs = passDraws(ScenePass::Translucent);
        u32 written = 0;
        for (const VisibleTranslucent &visible : visible_translucent) {
            const TranslucentMember *member = visible.member;
            if (!runs.empty() && sameSection(runs.back(), member->draw)) {
                ++runs.back().indexed.instance_count;
            } else {
                auto set = instanceSet(blended, *member->seal);
                if (!set) {
                    return Err(std::move(set).unwrap_err());
                }
                Draw &draw = runs.emplace_back(member->draw);
                draw.instances = set.unwrap();
                draw.indexed.instance_count = 1;
                draw.indexed.first_instance = written;
                draw.distance = visible.distance;
            }
            blended.rows[written++] = visible.row;
        }
        sweepSets(blended);
        for (usize pass = 0; pass < scene_pass_count; ++pass) {
            if (device_cull && pass != index(ScenePass::Translucent)) {
                continue;
            }
            auto uploaded = uploadRows(pass_rows[pass]);
            if (!uploaded) {
                return uploaded;
            }
        }
        return Ok(unit);
    }

    /// Runs the cull over the items' `total` instances on the host, and gives the opaque passes its rows and counts.
    Result<Unit, std::string> cullOnHost(u32 total) {
        if (total != 0) {
            auto ran = runCull(total);
            if (!ran) {
                return ran;
            }
        } else {
            for (VernonRuntimeProviderDrawRecord &record : batch_records) {
                record.instance_count = 0;
            }
        }
        for (usize item = 0; item < item_prefix.size(); ++item) {
            const u32 *fields = cull_items.data() + (item * cull_item_fields);
            if ((fields[2] & (cull_accept | 1U)) == 1U) {
                telemetry.view_culled_instances += fields[1] - item_views[item];
            }
        }
        for (const ScenePass pass : {ScenePass::Shadow, ScenePass::Depth, ScenePass::Forward}) {
            PassRows &rows = pass_rows[index(pass)];
            const VernonRuntimeProviderDrawRecord *counts = batch_records.data() + batch_base[index(pass)];
            // A batch draws only the visible rows at the start of its range, so the rest of the range keeps what an
            // earlier frame left and is neither copied nor uploaded again.
            for (usize at = 0; at < rows.batches.size(); ++at) {
                Batch &batch = rows.batches[at];
                batch.visible = counts[at].instance_count;
                const auto first = culled_rows.begin() + row_base[index(pass)] + batch.offset;
                std::copy_n(first, batch.visible, rows.rows.begin() + batch.offset);
            }
        }
        return Ok(unit);
    }

    /// Reads back the cull of the newest frame culled on the device, once it finished: the opaque passes' draws and the
    /// view-culled instances, which the host tier counts before its frames.
    Result<Unit, std::string> settle() {
        if (!device_cull || !cull_unsettled) {
            return Ok(unit);
        }
        cull_unsettled = false;
        std::vector<VernonRuntimeProviderDrawRecord> records(batch_records.size());
        if (!records.empty()) {
            auto read = cull_buffers[static_cast<usize>(CullTensor::Records)]->read(
                0, records.data(), records.size() * sizeof(VernonRuntimeProviderDrawRecord));
            if (!read) {
                return Err("instance cull records: " + read.unwrap_err());
            }
        }
        for (const ScenePass pass : {ScenePass::Shadow, ScenePass::Depth, ScenePass::Forward}) {
            const auto first = records.begin() + batch_base[index(pass)];
            device_draws[index(pass)] = static_cast<u64>(
                std::count_if(first, first + static_cast<std::ptrdiff_t>(pass_rows[index(pass)].batches.size()),
                              [](const auto &record) { return record.instance_count != 0; }));
        }
        if (!item_views.empty()) {
            auto read = cull_buffers[static_cast<usize>(CullTensor::ItemViews)]->read(0, item_views.data(),
                                                                                      item_views.size() * sizeof(u32));
            if (!read) {
                return Err("instance cull views: " + read.unwrap_err());
            }
        }
        for (usize item = 0; item < item_prefix.size(); ++item) {
            const u32 *fields = cull_items.data() + (item * cull_item_fields);
            if ((fields[2] & (cull_accept | 1U)) == 1U) {
                telemetry.view_culled_instances += fields[1] - item_views[item];
            }
        }
        return Ok(unit);
    }

    /// Drops the pass's instance sets its draws collected this frame do not name.
    static void sweepSets(PassRows &rows) {
        for (auto entry = rows.sets.begin(); entry != rows.sets.end();) {
            if (entry->second.used) {
                entry->second.used = false;
                ++entry;
            } else {
                entry = rows.sets.erase(entry);
            }
        }
    }

    /// Records the opaque pass when its batches or their instance sets changed since it recorded, and otherwise gives
    /// its recording the instance counts the cull wrote on the host; those the device cull writes it draws as they are.
    Result<Unit, std::string> drawBatches(ScenePass pass) {
        PassRows &rows = pass_rows[index(pass)];
        Option<RecordedPass> &current = recorded[index(pass)];
        if (device_cull) {
            const std::pair<const backend::DeviceBuffer *, u32> stream{
                cull_buffers[static_cast<usize>(CullTensor::Records)].get(), batch_base[index(pass)]};
            if (streamed[index(pass)] != stream) {
                current.reset();
                streamed[index(pass)] = stream;
            }
        }
        if (current && structure_current[index(pass)]) {
            if (device_cull) {
                return Ok(unit);
            }
            for (usize at = 0; at < rows.batches.size(); ++at) {
                current->draws[at].indexed.instance_count = rows.batches[at].visible;
            }
            return graph->setInstanceCounts(passes[index(pass)], batch_records.data() + batch_base[index(pass)],
                                            rows.batches.size());
        }
        std::vector<Draw> &next = passDraws(pass);
        for (const Batch &batch : rows.batches) {
            auto set = instanceSet(rows, *batch.seal);
            if (!set) {
                return Err(std::move(set).unwrap_err());
            }
            Draw &draw = next.emplace_back(batch.draw);
            draw.instances = set.unwrap();
            draw.indexed.instance_count = device_cull ? 0 : batch.visible;
            draw.indexed.first_instance = batch.offset;
        }
        sweepSets(rows);
        auto recorded_pass = recordPass(index(pass));
        if (!recorded_pass) {
            return recorded_pass;
        }
        structure_current[index(pass)] = true;
        return Ok(unit);
    }

    /// A pipeline switch rebinds every set, so no draw depends on which sets the Runtime keeps across the switch.
    /// `commands` receives the command of each draw; `stream`, when set, holds the draws' records.
    static program::ProgramGraphicsRecording record(const std::vector<Draw> &pass_draws, std::vector<usize> &commands,
                                                    Option<program::ProgramBufferBinding> stream) {
        program::ProgramGraphicsRecording recording;
        if (stream) {
            recording.streamRecords(std::move(*stream));
        }
        const PreparedPipeline *pipeline = nullptr;
        const std::string *group = nullptr;
        const ShadowTile *tile = nullptr;
        std::array<const program::ProgramSealedBindingSet *, 5> bound{};
        commands.clear();
        for (const Draw &draw : pass_draws) {
            if (draw.tile != tile) {
                tile = draw.tile;
                if (tile != nullptr) {
                    recording.setViewport(tile->viewport);
                    recording.setScissor(tile->viewport);
                }
            }
            if (draw.group != group) {
                if (group != nullptr) {
                    recording.popDebugGroup();
                }
                group = draw.group;
                if (group != nullptr) {
                    recording.pushDebugGroup(*group);
                }
            }
            if (draw.pipeline != pipeline) {
                pipeline = draw.pipeline;
                recording.bindPipeline(pipeline->pipeline);
                bound = {};
            }
            const std::array<const program::ProgramSealedBindingSet *, 5> sets{
                draw.material, draw.geometry, draw.geometry_data, draw.instances,
                tile != nullptr ? tile->set.get() : nullptr};
            for (usize slot = 0; slot < sets.size(); ++slot) {
                if (sets[slot] != nullptr && sets[slot] != bound[slot]) {
                    recording.bindSet(sets[slot]->shared_from_this());
                    bound[slot] = sets[slot];
                }
            }
            commands.push_back(recording.size());
            recording.drawIndexed(draw.indexed);
        }
        if (group != nullptr) {
            recording.popDebugGroup();
        }
        return recording;
    }

    /// The device cull's records of the opaque pass's `draws` batches, which its draws stream; none on the host tier,
    /// for the translucent pass, and for a pass without batches.
    Option<program::ProgramBufferBinding> deviceStream(usize pass, usize draws) const {
        if (!device_cull || pass == index(ScenePass::Translucent) || draws == 0) {
            return none;
        }
        const std::shared_ptr<backend::DeviceBuffer> &records = cull_buffers[static_cast<usize>(CullTensor::Records)];
        program::ProgramBufferBinding binding;
        binding.buffer = records->handle();
        binding.dtype = VERNON_DATA_U32;
        binding.byte_offset = static_cast<usize>(batch_base[pass]) * sizeof(VernonRuntimeProviderDrawRecord);
        binding.byte_size = draws * sizeof(VernonRuntimeProviderDrawRecord);
        binding.retained_resource = records;
        return binding;
    }

    /// Replaces only the values of the draws that changed while the collected draws keep the structure of those the
    /// pass recorded, and records them otherwise.
    Result<Unit, std::string> recordPass(usize pass) {
        std::vector<Draw> &next = collected[pass];
        Option<RecordedPass> &current = recorded[pass];
        if (current &&
            std::equal(current->draws.begin(), current->draws.end(), next.begin(), next.end(), sameStructure)) {
            for (usize at = 0; at < next.size(); ++at) {
                if (sameValues(current->draws[at].indexed, next[at].indexed)) {
                    continue;
                }
                auto edited = graph->setDraw(passes[pass], current->commands[at], next[at].indexed);
                if (!edited) {
                    return edited;
                }
            }
            current->draws.swap(next);
            return Ok(unit);
        }
        RecordedPass made;
        auto recording = record(next, made.commands, deviceStream(pass, next.size()));
        // A failed record leaves the recording no commands.
        current.reset();
        auto recorded_pass = graph->record(passes[pass], std::move(recording));
        if (!recorded_pass) {
            return recorded_pass;
        }
        made.draws.swap(next);
        current = std::move(made);
        return Ok(unit);
    }

    /// A frame that fails leaves recordings the mirrors may no longer match, so its passes record again.
    Result<Unit, std::string> prepareFrame(const FrameInputs &inputs) {
        auto prepared = prepareDraws(inputs);
        if (!prepared) {
            forgetDraws();
        }
        return prepared;
    }

    /// Stales the batches when a reposed proxy's geometry set is not the one they name. Runs after the tables are
    /// synchronized, so the proxy's geometry has its mirror.
    Result<Unit, std::string> checkReposed() {
        for (const RenderProxyHandle handle : reposed) {
            if (batches_stale) {
                break;
            }
            const ConstOptionRef<RenderProxy> proxy = scene->find(handle);
            if (!proxy || !hasFlags(proxy->get().flags, ProxyFlags::Visible)) {
                continue;
            }
            const u32 slot = handle.index;
            const Option<GeometryMirror> &mesh = geometry_mirror[proxy->get().geometry.index];
            if (slot >= batched_geometry_sets.size() || !mesh) {
                batches_stale = true;
                break;
            }
            auto found_set = mesh->row->geometrySet(proxy->get(), *this);
            if (!found_set) {
                return Err(std::move(found_set).unwrap_err());
            }
            batches_stale = found_set.unwrap()->get() != batched_geometry_sets[slot];
        }
        reposed.clear();
        return Ok(unit);
    }

    void forgetDraws() {
        for (usize pass = 0; pass < scene_pass_count; ++pass) {
            collected[pass].clear();
            recorded[pass].reset();
        }
        batches_stale = true;
    }

    Result<Unit, std::string> prepareDraws(const FrameInputs &inputs) {
        // Removals and rows come first: batches are built from the mirrors these steps bring up to date, and
        // instance sets bind the textures the flush leaves.
        auto consumed = consumeScene();
        if (!consumed) {
            return consumed;
        }
        auto synchronized = synchronizeTables();
        if (!synchronized) {
            return synchronized;
        }
        auto flushed = instances.flush();
        if (!flushed) {
            return Err(std::move(flushed).unwrap_err());
        }
        if (flushed.unwrap()) {
            for (PassRows &rows : pass_rows) {
                rows.sets.clear();
            }
            structure_current = {};
        }
        auto reposed_sets = checkReposed();
        if (!reposed_sets) {
            return reposed_sets;
        }
        if (batches_stale) {
            auto built = buildBatches();
            if (!built) {
                return built;
            }
        }
        auto values = updateFrameValues(inputs);
        if (!values) {
            return values;
        }
        auto drawn = collectDraws(inputs.view);
        if (!drawn) {
            return drawn;
        }
        auto shadow_values = updateShadowValues(inputs.lighting.shadows);
        if (!shadow_values) {
            return shadow_values;
        }
        // collectDraws gave the opaque passes their draws.
        return recordPass(index(ScenePass::Translucent));
    }

    /// Every batch has one membership per member and every translucent member one, each in the range of a proxy with
    /// a row and of the cull volume that sees the batch: the view for the depth, forward and translucent passes, the
    /// casters of the batch's cascade for the shadow pass.
    Result<Unit, std::string> validateMemberships() const {
        if (batches_stale) {
            return Ok(unit);
        }
        const u32 volumes = cullVolumes();
        if (membership_begin.empty() || (membership_begin.size() - 1) % volumes != 0 ||
            membership_begin.back() != memberships.size() ||
            !std::is_sorted(membership_begin.begin(), membership_begin.end())) {
            return Err("proxy memberships must be ranges by slot and cull volume");
        }
        std::array<std::vector<u32>, scene_pass_count> joined;
        for (usize pass = 0; pass < scene_pass_count; ++pass) {
            joined[pass].assign(
                pass == index(ScenePass::Translucent) ? translucent.size() : pass_rows[pass].batches.size(), 0);
        }
        for (usize key = 0; key + 1 < membership_begin.size(); ++key) {
            const usize slot = key / volumes;
            const usize volume = key % volumes;
            for (u32 member = membership_begin[key]; member < membership_begin[key + 1]; ++member) {
                const Membership &membership = memberships[member];
                if (membership.pass >= scene_pass_count || membership.index >= joined[membership.pass].size() ||
                    slot >= proxy_rows.size() || proxy_rows[slot].empty()) {
                    return Err("a proxy membership names no batch or no proxy with a row");
                }
                const bool shadow = membership.pass == index(ScenePass::Shadow);
                if ((volume > 0) != shadow ||
                    (shadow && pass_rows[membership.pass].batches[membership.index].cascade + 1 != volume) ||
                    (membership.pass == index(ScenePass::Translucent) && translucent[membership.index].proxy != slot)) {
                    return Err("a proxy membership must belong to its cull volume and proxy");
                }
                ++joined[membership.pass][membership.index];
            }
        }
        for (usize pass = 0; pass < scene_pass_count; ++pass) {
            for (usize joined_index = 0; joined_index < joined[pass].size(); ++joined_index) {
                const u32 expected =
                    pass == index(ScenePass::Translucent) ? 1 : pass_rows[pass].batches[joined_index].members;
                if (joined[pass][joined_index] != expected) {
                    return Err(std::string("the ") + pass_labels[pass] +
                               " pass's batches must have one membership per member");
                }
            }
        }
        return Ok(unit);
    }

    /// Exactly the proxies with a local tree hold a range of the cull tables, which holds their instances' rows; as
    /// last batched, the cull's memberships are keyed as `membership_begin` and name batches of the opaque passes,
    /// each with a row offset and a record.
    Result<Unit, std::string> validateCull() const {
        u32 held = 0;
        for (usize slot = 0; slot < cull_ranges.size(); ++slot) {
            const RowRange &range = cull_ranges[slot];
            const CullTree *local = slot < local_trees.size() ? local_trees[slot].get() : nullptr;
            if ((local != nullptr) != (range.capacity != 0) || (local != nullptr && range.capacity < local->size()) ||
                range.offset + range.capacity > cull_end) {
                return Err("exactly the proxies of many instances must hold a range of the cull tables");
            }
            for (u32 instance = 0; local != nullptr && instance < local->size(); ++instance) {
                if (cull_rows[range.offset + instance] != proxy_rows[slot][instance]) {
                    return Err("a proxy's range of the cull tables must hold its instances' rows");
                }
            }
            held += range.capacity;
        }
        for (usize slot = cull_ranges.size(); slot < local_trees.size(); ++slot) {
            if (local_trees[slot] != nullptr) {
                return Err("exactly the proxies of many instances must hold a range of the cull tables");
            }
        }
        if (held != cull_held || cull_rows.size() < cull_end ||
            cull_bounds.size() < static_cast<usize>(cull_end) * cull_bounds_fields) {
            return Err("the cull tables must hold every range");
        }
        if (batches_stale) {
            return Ok(unit);
        }
        u32 batches = 0;
        usize rows = 0;
        for (const ScenePass pass : {ScenePass::Shadow, ScenePass::Depth, ScenePass::Forward}) {
            if (batch_base[index(pass)] != batches || row_base[index(pass)] != rows) {
                return Err("the cull must list the opaque passes' batches and rows in pass order");
            }
            batches += static_cast<u32>(pass_rows[index(pass)].batches.size());
            rows += pass_rows[index(pass)].rows.size();
        }
        if (cull_begin.size() != membership_begin.size() || cull_begin.back() != cull_batches.size() ||
            !std::is_sorted(cull_begin.begin(), cull_begin.end()) || batch_rows.size() != batches ||
            batch_records.size() != batches || culled_rows.size() < rows ||
            std::any_of(cull_batches.begin(), cull_batches.end(), [&](u32 batch) { return batch >= batches; })) {
            return Err("the cull's memberships must name batches of the opaque passes");
        }
        return Ok(unit);
    }

    Result<Unit, std::string> validate() const {
        if (graph == nullptr) {
            return Err("scene passes are not linked");
        }
        std::array<std::unordered_set<const PreparedPipeline *>, scene_pass_count> pass_pipelines;
        // Pipelines of the kinds whose color draws bind a surface data set. A kind without a state has no rows, so
        // nothing draws with its pipelines.
        std::unordered_set<const PreparedPipeline *> surface_pipelines;
        for (const auto &[key, pipeline] : pipelines) {
            if (pipeline.program == nullptr || pipeline.pipeline == nullptr) {
                return Err("frame pipeline cache holds an unprepared pipeline");
            }
            pass_pipelines[index(key.pass)].insert(&pipeline);
            const auto kind = kind_states.find(key.kind);
            if (kind != kind_states.end() && kind->second.passes->surfaceData()) {
                surface_pipelines.insert(&pipeline);
            }
        }
        LiveSets geometry_sets;
        for (const auto &[kind, entry] : kind_states) {
            if (entry.passes == nullptr || entry.state == nullptr || entry.passes->name() != kind->name()) {
                return Err("geometry kind " + kind->name() + " has no state of its frame half");
            }
            auto valid = entry.state->validate(geometry_sets);
            if (!valid) {
                return Err("geometry kind " + kind->name() + ": " + valid.unwrap_err());
            }
        }
        LiveSets surface_sets;
        for (usize slot = 0; slot < geometry_mirror.size(); ++slot) {
            const Option<GeometryMirror> &entry = geometry_mirror[slot];
            if (!entry) {
                continue;
            }
            const auto kind = kind_states.find(entry->kind);
            if (entry->handle.index != slot || entry->row == nullptr || kind == kind_states.end() ||
                kind->second.passes->surfaceData() != (entry->row->surfaceData() != nullptr)) {
                return Err("geometry mirror row is inconsistent");
            }
            auto valid = entry->row->validate(geometry_sets);
            if (!valid) {
                return Err("geometry " + entry->kind->name() + ": " + valid.unwrap_err());
            }
            if (entry->row->surfaceData() != nullptr) {
                surface_sets.insert(entry->row->surfaceData().get());
            }
        }
        std::unordered_set<const program::ProgramSealedBindingSet *> material_sets;
        std::unordered_set<const program::ProgramSealedBindingSet *> raster_sets;
        for (usize slot = 0; slot < material_mirror.size(); ++slot) {
            const Option<MaterialMirror> &entry = material_mirror[slot];
            if (!entry) {
                continue;
            }
            if (entry->handle.index != slot || entry->instance == nullptr) {
                return Err("material mirror row is inconsistent");
            }
            const material::Material &material = entry->instance->material();
            const material::MaterialBlend blend = material.blend();
            const bool casts = castsDepth(blend);
            if (casts != (entry->raster != nullptr) ||
                (casts && pipelines.count(
                              {ScenePass::Depth, rasterBundle(material, ScenePass::Depth), staticMeshKind()}) == 0)) {
                return Err("material " + entry->instance->id().string() +
                           " must have a raster set and its depth pipeline exactly when it casts depth");
            }
            if (entry->raster != nullptr) {
                raster_sets.insert(entry->raster.get());
            }
            const auto prepared = pipelines.find({colorPass(blend).pass, colorBundle(material), staticMeshKind()});
            if (entry->set == nullptr || prepared == pipelines.end() || &prepared->second != entry->pipeline) {
                return Err("material " + entry->instance->id().string() +
                           " lacks a set sealed for the prepared pipeline of its blend's color pass");
            }
            material_sets.insert(entry->set.get());
            for (const KindPipelines &kind : entry->kind_pipelines) {
                for (usize pass = 0; pass < scene_pass_count; ++pass) {
                    const PreparedPipeline *cached = kind.passes[pass];
                    if (cached != nullptr && pass_pipelines[pass].count(cached) == 0) {
                        return Err("material " + entry->instance->id().string() + " caches a pipeline of another pass");
                    }
                }
            }
        }
        auto table_valid = instances.validate();
        if (!table_valid) {
            return table_valid;
        }
        usize rows_held = 0;
        for (const std::vector<u32> &rows : proxy_rows) {
            for (const u32 row : rows) {
                if (!instances.live(row)) {
                    return Err("a render proxy's instance row is not live");
                }
            }
            rows_held += rows.size();
        }
        if (rows_held != instances.liveRows()) {
            return Err("every live instance row must belong to one render proxy");
        }
        for (const RenderProxy &proxy : scene->proxies()) {
            const u32 slot = proxy.handle.index;
            if (slot >= proxy_rows.size() || proxy_rows[slot].size() != proxy.instanceCount() ||
                proxy_transforms[slot] != proxy.transform) {
                return Err("a render proxy must have a row per instance, written at its transform");
            }
            const CullTree *local = slot < local_trees.size() ? local_trees[slot].get() : nullptr;
            if ((local != nullptr) != (proxy.instances.size() > 1) ||
                (local != nullptr && local->size() != proxy.instances.size())) {
                return Err("a render proxy of many instances must have a tree of them, and only such a proxy");
            }
            if (local != nullptr) {
                auto local_valid = local->validate();
                if (!local_valid) {
                    return local_valid;
                }
            }
        }
        std::unordered_set<const program::ProgramSealedBindingSet *> live_instances;
        std::array<usize, scene_pass_count> members{};
        for (usize pass = 0; pass < scene_pass_count; ++pass) {
            const PassRows &rows = pass_rows[pass];
            const bool on_device = device_cull && pass != index(ScenePass::Translucent);
            const bool held =
                on_device
                    ? rows.uploaded.empty() && (rows.buffer == nullptr ||
                                                rows.buffer->byteSize() >= (rows.base + rows.rows.size()) * sizeof(u32))
                    : rows.rows.size() == rows.uploaded.size() &&
                          (rows.buffer != nullptr ? rows.buffer->byteSize() == rows.rows.size() * sizeof(u32)
                                                  : rows.rows.empty());
            if (!held) {
                return Err(std::string("the ") + pass_labels[pass] + " pass's row lists must match their buffer");
            }
            for (const auto &[key, cached] : rows.sets) {
                if (cached.set == nullptr || pass_pipelines[index(ScenePass::Depth)].count(key) == 0) {
                    return Err("an instance set must be sealed for a depth pipeline");
                }
                live_instances.insert(cached.set.get());
            }
            for (const Batch &batch : rows.batches) {
                const auto range = rows.ranges.find(SectionOrder::key(batch.draw));
                if (range == rows.ranges.end() || range->second.offset != batch.offset ||
                    range->second.capacity < batch.room || batch.members == 0 || batch.room < batch.members ||
                    batch.visible > batch.room || pass_pipelines[index(ScenePass::Depth)].count(batch.seal) == 0) {
                    return Err(std::string("the ") + pass_labels[pass] +
                               " pass's batches must have members and hold their rows' range");
                }
                members[pass] += batch.room;
            }
            if (pass == index(ScenePass::Translucent)) {
                continue;
            }
            if (rows.ranges.size() != rows.batches.size() || rows.end > rows.rows.size()) {
                return Err(std::string("the ") + pass_labels[pass] +
                           " pass's row ranges must be its batches' and lie inside its row lists");
            }
            // Held and free ranges tile [0, end) without overlapping, and no two free ranges touch.
            std::vector<std::tuple<u32, u32, bool>> spans;
            for (const auto &[draw, range] : rows.ranges) {
                spans.emplace_back(range.offset, range.capacity, false);
            }
            for (const auto &[offset, size] : rows.free_ranges) {
                spans.emplace_back(offset, size, true);
            }
            std::sort(spans.begin(), spans.end());
            u32 at = 0;
            bool free_before = false;
            for (const auto &[offset, size, free] : spans) {
                if (offset != at || size == 0 || (free && free_before)) {
                    return Err(std::string("the ") + pass_labels[pass] + " pass's row ranges must tile its rows");
                }
                at += size;
                free_before = free;
            }
            if (at != rows.end || free_before) {
                return Err(std::string("the ") + pass_labels[pass] + " pass's row ranges must end at its last range");
            }
        }
        if (translucent_room > pass_rows[index(ScenePass::Translucent)].rows.size()) {
            return Err("the translucent members overrun the translucent pass's row lists");
        }
        for (const TranslucentMember &member : translucent) {
            if (member.proxy >= proxy_rows.size() || proxy_rows[member.proxy].empty() || member.seal == nullptr) {
                return Err("a translucent member has no instance row");
            }
        }
        auto tree_valid = cull_tree.validate();
        if (!tree_valid) {
            return tree_valid;
        }
        if (cull_tree.size() != scene->proxies().size()) {
            return Err("the cull tree must hold every render proxy's bounds");
        }
        for (const RenderProxy &proxy : scene->proxies()) {
            const u32 slot = proxy.handle.index;
            if (slot >= vertex_reach.size() || vertex_reach[slot] != materialReach(proxy) ||
                !cull_tree.contains(slot)) {
                return Err("render proxy bounds must grow by the vertex offset of its materials");
            }
            const geometry::AxisAlignedBound3d expected = cullBounds(proxy);
            const geometry::AxisAlignedBound3d &placed = cull_tree.bounds(slot);
            if (expected.valid() &&
                (placed.minVertex() != expected.minVertex() || placed.maxVertex() != expected.maxVertex())) {
                return Err("render proxy bounds must grow by the vertex offset of its materials");
            }
        }
        auto memberships_valid = validateMemberships();
        if (!memberships_valid) {
            return memberships_valid;
        }
        auto cull_valid = validateCull();
        if (!cull_valid) {
            return cull_valid;
        }
        // The depth and shadow pipelines that read a material's raster set: all but the passes' own.
        std::unordered_set<const PreparedPipeline *> raster_pipelines;
        for (const auto &[key, pipeline] : pipelines) {
            if ((key.pass == ScenePass::Depth && key.bundle != depth_bundle) ||
                (key.pass == ScenePass::Shadow && key.bundle != shadow_bundle)) {
                raster_pipelines.insert(&pipeline);
            }
        }
        if (shadow_tiles.size() != shadow_settings.cascades || shadow_atlas.tiles.size() != shadow_settings.cascades ||
            cascades.cascades.size() > shadow_tiles.size()) {
            return Err("frame must have one shadow tile per cascade of its settings");
        }
        for (const ShadowTile &tile : shadow_tiles) {
            if (tile.set == nullptr) {
                return Err("shadow tile has no cascade set");
            }
        }
        for (const Draw &draw : recordedDraws(ScenePass::Shadow)) {
            if (draw.tile == nullptr || draw.tile < shadow_tiles.data() ||
                draw.tile >= shadow_tiles.data() + shadow_tiles.size() ||
                (draw.tile >= shadow_tiles.data() + cascades.cascades.size() && draw.indexed.instance_count != 0)) {
                return Err("a shadow draw draws into no cascade of the last frame");
            }
        }
        // A draw missing a set would silently draw a placeholder (decision 1), so coverage is checked here.
        const auto drawn = [this](ScenePass pass) {
            usize instances_drawn = 0;
            for (const Draw &draw : recordedDraws(pass)) {
                instances_drawn += draw.indexed.instance_count;
            }
            return instances_drawn;
        };
        if (members[index(ScenePass::Depth)] != members[index(ScenePass::Forward)] ||
            drawn(ScenePass::Depth) != drawn(ScenePass::Forward)) {
            return Err("every opaque and masked section must draw in both the depth and the forward pass");
        }
        const std::vector<Draw> &translucent = recordedDraws(ScenePass::Translucent);
        if (!std::is_sorted(translucent.begin(), translucent.end(), backToFront)) {
            return Err("translucent draws must be recorded back to front");
        }
        for (usize pass = 0; pass < scene_pass_count; ++pass) {
            const Option<RecordedPass> &entry = recorded[pass];
            if (!entry) {
                continue;
            }
            if (entry->commands.size() != entry->draws.size() ||
                std::adjacent_find(entry->commands.begin(), entry->commands.end(), std::greater_equal<>{}) !=
                    entry->commands.end()) {
                return Err(std::string("the ") + pass_labels[pass] +
                           " pass must know the command of each recorded draw, in recording order");
            }
            const bool color = pass == index(ScenePass::Forward) || pass == index(ScenePass::Translucent);
            for (const Draw &draw : entry->draws) {
                const bool material_live =
                    color ? material_sets.count(draw.material) != 0
                          : (raster_pipelines.count(draw.pipeline) != 0 ? raster_sets.count(draw.material) != 0
                                                                        : draw.material == nullptr);
                if (pass_pipelines[pass].count(draw.pipeline) == 0) {
                    return Err(std::string("a ") + pass_labels[pass] + " draw uses a pipeline of another pass");
                }
                if (geometry_sets.count(draw.geometry) == 0 || live_instances.count(draw.instances) == 0 ||
                    !material_live) {
                    return Err("a recorded draw lacks a live geometry, instance, material or raster set");
                }
                const bool reads_surface_data = color && surface_pipelines.count(draw.pipeline) != 0;
                if (reads_surface_data ? surface_sets.count(draw.geometry_data) == 0 : draw.geometry_data != nullptr) {
                    return Err(std::string("a ") + pass_labels[pass] +
                               " draw must bind a live surface data set exactly when its geometry has one");
                }
            }
        }
        return Ok(unit);
    }
};

ScenePasses::ScenePasses(RenderScene &scene, const GeometryTable &geometry, const MaterialInstanceTable &materials,
                         const ShadowSettings &shadows, bool sky_light, FrameTier tier)
    : state_(std::make_unique<State>()) {
    state_->sky_light = sky_light;
    state_->device_cull = tier == FrameTier::High;
    state_->scene = &scene;
    state_->geometry = &geometry;
    state_->materials = &materials;
    state_->shadow_settings = shadows;
    state_->resources = std::make_unique<material::AssetMaterialResourceResolver>(backend::Runtime::halDevice());
}

ScenePasses::~ScenePasses() = default;

FrameCapabilities ScenePasses::requirements() const {
    return FrameCapabilities::of(state_->device_cull ? FrameTier::High : FrameTier::Compatibility);
}

Result<Unit, std::string> ScenePasses::setup(RenderGraphBuilder &builder, const FrameTargets &targets) {
    return state_->setup(builder, targets);
}

Result<Unit, std::string> ScenePasses::linked(RenderGraph &graph) { return state_->linked(graph); }

Result<Unit, std::string> ScenePasses::prepare(RenderGraph &graph, const FrameInputs &inputs) {
    if (&graph != state_->graph) {
        return Err("scene passes prepare a frame of another render graph");
    }
    return state_->prepareFrame(inputs);
}

Result<Unit, std::string> ScenePasses::validate(const RenderGraph &graph) const {
    if (&graph != state_->graph) {
        return Err("scene passes serve another render graph");
    }
    return state_->validate();
}

GraphTexture ScenePasses::shadowMap() const { return state_->shadow_map; }

const SceneTelemetry &ScenePasses::telemetry() const { return state_->telemetry; }

Result<Unit, std::string> ScenePasses::settle() { return state_->settle(); }

void ScenePasses::countDraws(RenderGraphTelemetry &graph) const {
    for (FramePassTelemetry &pass : graph.passes) {
        for (const ScenePass scene_pass : {ScenePass::Shadow, ScenePass::Depth, ScenePass::Forward}) {
            const Option<u64> &draws = state_->device_draws[index(scene_pass)];
            if (draws && pass.pass == pass_labels[index(scene_pass)]) {
                pass.counts.draws += *draws;
            }
        }
    }
}

} // namespace vernon::render

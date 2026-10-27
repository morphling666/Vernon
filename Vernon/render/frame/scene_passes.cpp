#include "render/frame/scene_passes.h"

#include "asset/asset_service.h"
#include "backends/runtime.h"
#include "render/frame/cull_tree.h"
#include "render/frame/device_buffer.h"
#include "render/frame/frame_values.h"
#include "render/frame/geometry_kind_passes.h"
#include "render/frame/instance_table.h"
#include "render/frame/mesh_geometry_passes.h"
#include "render/material/asset/material_binding.h"
#include "render/scene/mesh_geometry.h"
#include "render/texture/texture_binding.h"

#include <algorithm>
#include <functional>
#include <map>
#include <tuple>
#include <unordered_set>
#include <utility>
#include <vector>

namespace vernon::render {
namespace {

enum class ScenePass : u8 { Shadow, Depth, Forward, Translucent };
constexpr usize scene_pass_count = 4;
constexpr std::array<const char *, scene_pass_count> pass_labels{"shadow", "depth", "forward", "translucent"};

constexpr usize index(ScenePass pass) { return static_cast<usize>(pass); }

constexpr const char *shadow_bundle = "programs/materials/shadow";
constexpr const char *masked_shadow_bundle = "programs/materials/masked_shadow";
constexpr const char *depth_bundle = "programs/materials/depth";
constexpr const char *masked_depth_bundle = "programs/materials/masked_depth";
// The color passes' own variants and placeholder materials: the surface and blend of each instance fix its pass's
// Program and `material.*` reflection, so they must be library materials that always exist.
constexpr const char *forward_material = "materials/default_lit";
constexpr const char *translucent_material = "materials/unlit_translucent";

constexpr const char *instance_group = "instances.";
constexpr const char *material_group = "material.";
constexpr const char *cascade_group = "cascade.";
constexpr const char *cascade_constants = "cascade.constants";
constexpr const char *mask_constants = "opacity_mask.constants";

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

// contexts.py's `Instances`: origin high, origin low and the rows of rotation-scale; the object ID and whether the
// instance receives shadows.
constexpr u32 instance_float_texels = 5;
constexpr u32 instance_uint_texels = 2;
// What decides a proxy's batches rather than only its row.
constexpr ProxyFlags batch_flags = ProxyFlags::Visible | ProxyFlags::CastShadow;
// The cull classes of proxies batched as visible, and of those of them that cast shadows.
constexpr u8 cull_drawn = 1;
constexpr u8 cull_casts = 2;

void writeInstance(InstanceTable &table, u32 row, const RenderProxy &proxy, u32 instance) {
    const InstancePlacement placement = placeInstance(proxy.transform, proxy.instanceTransform(instance));
    const Eigen::Matrix3f &linear = placement.linear;
    const auto [high, low] = splitHighLow(placement.translation);
    std::array<f32, instance_float_texels * 4> floats{};
    for (usize axis = 0; axis < 3; ++axis) {
        floats[axis] = static_cast<f32>(high[axis]);
        floats[4 + axis] = static_cast<f32>(low[axis]);
        for (usize column = 0; column < 3; ++column) {
            floats[8 + (axis * 4) + column] =
                linear(static_cast<Eigen::Index>(axis), static_cast<Eigen::Index>(column));
        }
    }
    const std::array<u32, instance_uint_texels> uints{
        (hasFlags(proxy.flags, ProxyFlags::Selectable) ? proxy.pick_ids[instance] + 1 : 0) |
            (hasFlags(proxy.flags, ProxyFlags::Selected) ? selected_object_bit : 0),
        hasFlags(proxy.flags, ProxyFlags::ReceiveShadow) ? 1U : 0U};
    table.write(row, floats.data(), uints.data());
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

/// Bounds in a proxy's space placed by the proxy's transform.
geometry::AxisAlignedBound3d placeBounds(const geometry::AxisAlignedBound3d &local, const ProxyTransform &proxy) {
    const Eigen::Matrix3d linear = (proxy.rotation.toRotationMatrix() * proxy.scale.asDiagonal()).cast<f64>();
    return geometry::AxisAlignedBound3d::fromCenter(proxy.translation + (linear * local.center()),
                                                    linear.cwiseAbs() * local.halfExtent());
}
/// Binds the `instances.*` group: `table`'s textures and `rows`'s row lists from element `offset` to their end.
Result<Unit, std::string> bindInstances(program::ProgramBindingSet &bindings, const std::string &prefix,
                                        const InstanceTable &table, const std::shared_ptr<DeviceBuffer> &rows,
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
         {bindings.bind(prefix + "instances.row", render::table(rows, VERNON_DATA_U32, {count}, offset * sizeof(u32))),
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
        // The `opacity_mask.*` set of the masked depth pipeline; null unless the blend is Masked.
        SealedSet mask;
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
    /// slot holds the mask set, null for opaque sections.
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

    /// A pass's instance row lists on the device and the sets binding ranges of them. A set binds its range up to the
    /// buffer's end, so it depends only on the sealing pipeline and the range's offset.
    struct PassRows {
        std::vector<Batch> batches;
        std::vector<u32> rows;
        /// What the buffer holds.
        std::vector<u32> uploaded;
        std::shared_ptr<DeviceBuffer> buffer;
        std::map<std::pair<const PreparedPipeline *, u32>, CachedSet> sets;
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

    /// Orders batches as they record: by tile first, since each tile switch sets the viewport and scissor, then so
    /// that consecutive draws rebind few sets.
    struct SectionOrder {
        static auto key(const Draw &draw) {
            const auto &index = draw.indexed.index;
            return std::make_tuple(draw.tile, draw.pipeline, draw.material, draw.geometry, draw.geometry_data,
                                   draw.group, index.buffer.index, index.buffer.generation, index.byte_offset,
                                   index.byte_size, index.retained_resource.get(), index.index_count,
                                   draw.indexed.first_index_byte_offset, draw.indexed.base_vertex);
        }
        bool operator()(const Draw &left, const Draw &right) const { return key(left) < key(right); }
    };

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
    // Set by every change to what draws together: proxies added, removed or given other geometry, materials, flags
    // of `batch_flags` or kind data, and mirrors rebuilt or dropped, which replaces sets the batches name.
    bool batches_stale{true};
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
    // Scratch of collectDraws: the volumes, and for proxies with a local tree, the volumes that see the proxy.
    std::vector<CullVolume> cull_volumes;
    CullLists visible_lists;
    std::vector<u8> instanced_volumes;
    std::vector<u32> instanced_visible;
    std::vector<CullVolume> local_volumes;
    CullLists local_lists;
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
    std::shared_ptr<DeviceBuffer> placeholder_rows;
    SceneTelemetry telemetry;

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

    Result<const PreparedPipeline *, std::string> maskedDepthPipeline(GeometryKindId kind) {
        return prepare(ScenePass::Depth, masked_depth_bundle, kind, nullptr);
    }

    Result<const PreparedPipeline *, std::string> shadowPipeline(GeometryKindId kind) {
        return prepare(ScenePass::Shadow, shadow_bundle, kind, nullptr);
    }

    Result<const PreparedPipeline *, std::string> maskedShadowPipeline(GeometryKindId kind) {
        return prepare(ScenePass::Shadow, masked_shadow_bundle, kind, nullptr);
    }

    Result<const PreparedPipeline *, std::string> colorPipeline(const material::Material &material,
                                                                GeometryKindId kind) {
        return prepare(colorPass(material.blend()).pass, colorBundle(material), kind, &material.surface());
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
        const bool masked = material.mask != nullptr;
        Result<const PreparedPipeline *, std::string> prepared = Ok<const PreparedPipeline *>(nullptr);
        switch (pass) {
        case ScenePass::Shadow:
            prepared = masked ? maskedShadowPipeline(kind) : shadowPipeline(kind);
            break;
        case ScenePass::Depth:
            prepared = masked ? maskedDepthPipeline(kind) : depthPipeline(kind);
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
        auto rows = upload(std::vector<u32>{placeholder_row}, vertex_buffer_usage);
        if (!rows) {
            return Err(std::move(rows).unwrap_err());
        }
        placeholder_rows = std::move(rows).unwrap();
        shadow_map = builder.createTexture({"shadow_map", TextureDimension::Texture2D, TextureFormat::D32Float,
                                            std::array<u32, 3>{shadow_atlas.extent[0], shadow_atlas.extent[1], 1},
                                            TextureLifetime::Frame, true});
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
                // Forward clears the color and ID targets and tests against the prepass's depth; the translucent
                // pass composites over what forward and the sky wrote.
                const Load load = pass == ScenePass::Forward ? Load::Clear : Load::Preserve;
                declared.perDraw(material_group, material_placeholder(pass))
                    .value("lighting")
                    .value("shadows")
                    .texture("shadow_map", shadow_map)
                    .depth({targets.scene_depth, Load::Preserve})
                    .color({0, targets.hdr_color, load})
                    .color({1, targets.object_ids, load});
                break;
            }
            }
            passes[pass_index] = declared.pass();
        }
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
        // Every proxy gets its row and bounds now, so the pending delta carries nothing they lack.
        std::vector<CullTree::Entry> entries;
        entries.reserve(scene->proxies().size());
        for (const RenderProxy &proxy : scene->proxies()) {
            writeRows(proxy);
            placeInstances(proxy);
            entries.push_back({proxy.handle.index, proxy.world_bounds, 0});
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

    /// Builds the tree of the proxy's instances in its space, when it has more than one.
    void placeInstances(const RenderProxy &proxy) {
        const u32 slot = proxy.handle.index;
        if (local_trees.size() <= slot) {
            local_trees.resize(slot + 1);
            local_reach.resize(slot + 1);
        }
        if (proxy.instances.size() < 2) {
            local_trees[slot].reset();
            return;
        }
        std::vector<CullTree::Entry> entries;
        entries.reserve(proxy.instances.size());
        f64 reach = 0.0;
        for (u32 instance = 0; instance < proxy.instances.size(); ++instance) {
            const geometry::AxisAlignedBound3d bounds =
                computeWorldBounds(proxy.local_bounds, proxy.instances[instance]);
            reach = std::max(reach, bounds.minVertex().cwiseAbs().cwiseMax(bounds.maxVertex().cwiseAbs()).maxCoeff());
            entries.push_back({instance, bounds, cull_drawn | cull_casts});
        }
        if (local_trees[slot] == nullptr) {
            local_trees[slot] = std::make_unique<CullTree>();
        }
        local_trees[slot]->build(entries);
        local_reach[slot] = reach;
    }

    /// The view and the casters of each cascade of the settings.
    u32 cullVolumes() const { return 1 + static_cast<u32>(shadow_tiles.size()); }

    /// A proxy enters the tree unclassed; batching classes it.
    void placeInTree(const RenderProxy &proxy) {
        if (cull_tree.contains(proxy.handle.index)) {
            cull_tree.move(proxy.handle.index, proxy.world_bounds);
        } else {
            cull_tree.insert({proxy.handle.index, proxy.world_bounds, 0});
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
                hasDirty(update.dirty, ProxyDirty::Materials) || hasDirty(update.dirty, ProxyDirty::KindData) ||
                (flags && (slot >= row_flags.size() || row_flags[slot] != (proxy->get().flags & batch_flags)))) {
                batches_stale = true;
            }
            if (added || instances_changed || hasDirty(update.dirty, ProxyDirty::Transform) || flags) {
                writeRows(proxy->get());
            }
            const bool local_bounds =
                hasDirty(update.dirty, ProxyDirty::Geometry) || hasDirty(update.dirty, ProxyDirty::KindData);
            if (added || instances_changed || local_bounds) {
                placeInstances(proxy->get());
            }
            if (added || instances_changed || local_bounds || hasDirty(update.dirty, ProxyDirty::Transform)) {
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
        if (material.blend() == material::MaterialBlend::Masked) {
            // Only the prepass discards; forward tests EQUAL against its depth and so shades the kept pixels only.
            auto masked = maskedDepthPipeline(staticMeshKind());
            if (!masked) {
                return Err(std::move(masked).unwrap_err());
            }
            program::ProgramBindingSet mask_set(masked.unwrap()->program);
            auto mask_bound = bindOpacityMask(mask_set, *masked.unwrap()->program, *material.opacityMask(), *resources);
            if (!mask_bound) {
                return Err("material " + row.value->id().string() + ": " + mask_bound.unwrap_err());
            }
            auto mask_sealed = sealSet(mask_set, *masked.unwrap());
            if (!mask_sealed) {
                return Err(std::move(mask_sealed).unwrap_err());
            }
            mirror.mask = std::move(mask_sealed).unwrap();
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
        return synchronize(material_mirror, *materials, batches_stale,
                           [this](const MaterialInstanceTable::Row &row) { return mirrorMaterial(row); });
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
        auto view_set = setStruct(
            *graph,
            {graphPass(ScenePass::Shadow), graphPass(ScenePass::Depth), graphPass(ScenePass::Forward),
             graphPass(ScenePass::Translucent)},
            "view", {{"view_projection", rowMajor(view.viewProjection())}, {"camera_high", high}, {"camera_low", low}});
        if (!view_set) {
            return view_set;
        }
        const Eigen::Vector3d sun = lighting.direction.cast<f64>().normalized();
        return setStruct(*graph, {graphPass(ScenePass::Forward), graphPass(ScenePass::Translucent)}, "lighting",
                         {{"direction", xyz0(sun)},
                          {"radiance", xyz0(inputs.surface_radiance)},
                          {"ambient", xyz0(lighting.ambient)}});
    }

    /// Runs after collectDraws, whose casters fix the cascades' near planes.
    Result<Unit, std::string> updateShadowValues(const FrameShadows &shadows) {
        return setStruct(
            *graph, {graphPass(ScenePass::Shadow), graphPass(ScenePass::Forward), graphPass(ScenePass::Translucent)},
            "shadows", shadowFields(cascades, shadow_atlas, shadow_settings.resolution, shadows));
    }

    /// Makes the pass's row lists hold `count` rows, replacing the buffer with one at least twice as large when they do
    /// not; the sets of the old buffer go with it.
    Result<Unit, std::string> sizeRows(PassRows &rows, usize count) {
        if (count == 0 || (rows.buffer != nullptr && rows.rows.size() >= count)) {
            return Ok(unit);
        }
        rows.rows.assign(std::max(count, rows.rows.size() * 2), 0);
        auto buffer = upload(rows.rows, vertex_buffer_usage);
        if (!buffer) {
            return Err("instance row lists: " + buffer.unwrap_err());
        }
        rows.buffer = std::move(buffer).unwrap();
        rows.uploaded = rows.rows;
        rows.sets.clear();
        return Ok(unit);
    }

    /// Who draws together: every visible proxy's sections join the batch of their section key in each pass they draw
    /// in, or the translucent members. The shadow, depth and forward batches draw whatever the view, with an instance
    /// count of 0 when none of their members is visible, so their draws keep their structure until membership changes.
    Result<Unit, std::string> buildBatches() {
        std::array<std::map<Draw, usize, SectionOrder>, scene_pass_count> keyed;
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
            const auto inserted = keyed[index(pass)].emplace(draw, batches.size());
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
                    // The mask set is sealed for the masked depth pipeline; the masked shadow Program reads the same
                    // `opacity_mask.*` endpoints, so it serves that pipeline too.
                    auto shadow = sectionPipeline(material, mesh.kind, ScenePass::Shadow);
                    if (!shadow) {
                        return Err(std::move(shadow).unwrap_err());
                    }
                    for (u32 cascade = 0; cascade < shadow_tiles.size(); ++cascade) {
                        add(ScenePass::Shadow,
                            {shadow.unwrap(), material.mask.get(), geometry_set, nullptr, nullptr, indexed, nullptr,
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
                add(ScenePass::Depth, {depth.unwrap(), material.mask.get(), geometry_set, nullptr, nullptr, indexed},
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
            u32 offset = 0;
            for (const auto &entry : keyed[index(pass)]) {
                Batch &batch = rows.batches[entry.second];
                batch.offset = offset;
                offset += batch.room;
                order_of[index(pass)][entry.second] = static_cast<u32>(ordered.size());
                ordered.push_back(std::move(batch));
            }
            rows.batches.swap(ordered);
            auto sized = sizeRows(rows, offset);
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
        batches_stale = false;
        ++telemetry.batch_builds;
        return Ok(unit);
    }

    /// The set of the instances `seal`'s kind draws from `offset` on in the pass's row lists.
    Result<const program::ProgramSealedBindingSet *, std::string>
    instanceSet(PassRows &rows, const PreparedPipeline &seal, u32 offset) {
        CachedSet &cached = rows.sets[{&seal, offset}];
        cached.used = true;
        if (cached.set != nullptr) {
            return Ok(cached.set.get());
        }
        program::ProgramBindingSet set(seal.program);
        auto bound = bindInstances(set, "", instances, rows.buffer, offset);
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

    /// Uploads the span of the row lists that differs from what the buffer holds.
    Result<Unit, std::string> uploadRows(PassRows &rows) {
        const auto first = std::mismatch(rows.rows.begin(), rows.rows.end(), rows.uploaded.begin()).first;
        if (first == rows.rows.end()) {
            return Ok(unit);
        }
        const auto last = std::mismatch(rows.rows.rbegin(), rows.rows.rend(), rows.uploaded.rbegin()).first.base();
        const auto begin = static_cast<usize>(first - rows.rows.begin());
        const auto end = static_cast<usize>(last - rows.rows.begin());
        auto written = rows.buffer->write(begin * sizeof(u32), rows.rows.data() + begin, (end - begin) * sizeof(u32));
        if (!written) {
            return written;
        }
        std::copy(first, last, rows.uploaded.begin() + static_cast<std::ptrdiff_t>(begin));
        return Ok(unit);
    }

    /// Culls the proxies against the view and the casters of each cascade in one walk of the cull tree, writes each
    /// batch's visible members' rows at the start of its range and collects its draw with that instance count, so the
    /// frame costs in what is visible rather than in what is batched. Translucent members visible in the view draw
    /// back to front, one draw per run of equal sections, so that pass's structure follows the view.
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
        for (PassRows &rows : pass_rows) {
            for (Batch &batch : rows.batches) {
                batch.visible = 0;
            }
        }
        const u32 volumes = cullVolumes();
        visible_translucent.clear();
        // Fills the batches and translucent members `volume` sees an instance of a proxy in, `bounds` being the
        // instance's world bounds.
        const auto fill = [&](u32 slot, usize volume, u32 instance, const geometry::AxisAlignedBound3d &bounds) {
            if (volume > 0) {
                cascades.includeCaster(volume - 1, bounds);
            }
            const u32 row = proxy_rows[slot][instance];
            const usize key = (static_cast<usize>(slot) * volumes) + volume;
            for (u32 member = membership_begin[key]; member < membership_begin[key + 1]; ++member) {
                const Membership &membership = memberships[member];
                if (membership.pass == index(ScenePass::Translucent)) {
                    visible_translucent.push_back(
                        {&translucent[membership.index], (bounds.center() - view.position).squaredNorm(), row});
                    continue;
                }
                PassRows &rows = pass_rows[membership.pass];
                Batch &batch = rows.batches[membership.index];
                rows.rows[batch.offset + batch.visible++] = row;
            }
        };
        instanced_volumes.resize(cull_tree.capacity());
        instanced_visible.clear();
        for (usize volume = 0; volume < cull_volumes.size(); ++volume) {
            for (const u32 slot : visible_lists[volume]) {
                if (slot < local_trees.size() && local_trees[slot] != nullptr) {
                    if (instanced_volumes[slot] == 0) {
                        instanced_visible.push_back(slot);
                    }
                    instanced_volumes[slot] |= static_cast<u8>(1U << volume);
                    continue;
                }
                fill(slot, volume, 0, cull_tree.bounds(slot));
            }
        }
        // A proxy of many instances culls them in its own tree, against the volumes that see the proxy.
        for (const u32 slot : instanced_visible) {
            const ProxyTransform &transform = proxy_transforms[slot];
            std::array<usize, max_cull_volumes> volume_of{};
            local_volumes.clear();
            for (usize volume = 0; volume < cull_volumes.size(); ++volume) {
                if ((instanced_volumes[slot] & (1U << volume)) != 0) {
                    volume_of[local_volumes.size()] = volume;
                    local_volumes.push_back(localVolume(cull_volumes[volume], transform, local_reach[slot]));
                }
            }
            instanced_volumes[slot] = 0;
            for (std::vector<u32> &list : local_lists) {
                list.clear();
            }
            const CullTree &tree = *local_trees[slot];
            auto local_culled = tree.cull(local_volumes, local_lists);
            if (!local_culled) {
                return Err(std::move(local_culled).unwrap_err());
            }
            for (usize local = 0; local < local_volumes.size(); ++local) {
                for (const u32 instance : local_lists[local]) {
                    fill(slot, volume_of[local], instance, placeBounds(tree.bounds(instance), transform));
                }
                if (volume_of[local] == 0) {
                    telemetry.view_culled_instances += tree.size() - local_lists[local].size();
                }
            }
        }
        telemetry.view_culled_proxies += drawn_proxies - visible_lists[0].size();
        for (const ScenePass pass : {ScenePass::Shadow, ScenePass::Depth, ScenePass::Forward}) {
            PassRows &rows = pass_rows[index(pass)];
            for (const Batch &batch : rows.batches) {
                auto set = instanceSet(rows, *batch.seal, batch.offset);
                if (!set) {
                    return Err(std::move(set).unwrap_err());
                }
                Draw &draw = passDraws(pass).emplace_back(batch.draw);
                draw.instances = set.unwrap();
                draw.indexed.instance_count = batch.visible;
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
                auto set = instanceSet(blended, *member->seal, written);
                if (!set) {
                    return Err(std::move(set).unwrap_err());
                }
                Draw &draw = runs.emplace_back(member->draw);
                draw.instances = set.unwrap();
                draw.indexed.instance_count = 1;
                draw.distance = visible.distance;
            }
            blended.rows[written++] = visible.row;
        }
        for (PassRows &rows : pass_rows) {
            auto uploaded = uploadRows(rows);
            if (!uploaded) {
                return uploaded;
            }
            for (auto entry = rows.sets.begin(); entry != rows.sets.end();) {
                if (entry->second.used) {
                    entry->second.used = false;
                    ++entry;
                } else {
                    entry = rows.sets.erase(entry);
                }
            }
        }
        return Ok(unit);
    }

    /// A pipeline switch rebinds every set, so no draw depends on which sets the Runtime keeps across the switch.
    /// `commands` receives the command of each draw.
    static program::ProgramGraphicsRecording record(const std::vector<Draw> &pass_draws, std::vector<usize> &commands) {
        program::ProgramGraphicsRecording recording;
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
        auto recording = record(next, made.commands);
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
        for (usize pass = 0; pass < scene_pass_count; ++pass) {
            auto recorded_pass = recordPass(pass);
            if (!recorded_pass) {
                return recorded_pass;
            }
        }
        return Ok(unit);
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
        std::unordered_set<const program::ProgramSealedBindingSet *> mask_sets;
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
            const bool masked = blend == material::MaterialBlend::Masked;
            if (masked != (entry->mask != nullptr) ||
                (masked && pipelines.count({ScenePass::Depth, masked_depth_bundle, staticMeshKind()}) == 0)) {
                return Err("material " + entry->instance->id().string() +
                           " must have a mask set and a masked depth pipeline exactly when it is masked");
            }
            if (entry->mask != nullptr) {
                mask_sets.insert(entry->mask.get());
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
            if (rows.rows.size() != rows.uploaded.size() ||
                (rows.buffer != nullptr ? rows.buffer->byteSize() != rows.rows.size() * sizeof(u32)
                                        : !rows.rows.empty())) {
                return Err(std::string("the ") + pass_labels[pass] + " pass's row lists must match their buffer");
            }
            for (const auto &[key, cached] : rows.sets) {
                if (cached.set == nullptr || pass_pipelines[index(ScenePass::Depth)].count(key.first) == 0) {
                    return Err("an instance set must be sealed for a depth pipeline");
                }
                live_instances.insert(cached.set.get());
            }
            for (const Batch &batch : rows.batches) {
                if (batch.offset != members[pass] || batch.members == 0 || batch.room < batch.members ||
                    batch.visible > batch.room || pass_pipelines[index(ScenePass::Depth)].count(batch.seal) == 0) {
                    return Err(std::string("the ") + pass_labels[pass] +
                               " pass's batches must have members and tile its row lists in order");
                }
                members[pass] += batch.room;
            }
            if (members[pass] > rows.rows.size()) {
                return Err(std::string("the ") + pass_labels[pass] + " pass's batches overrun its row lists");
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
        auto memberships_valid = validateMemberships();
        if (!memberships_valid) {
            return memberships_valid;
        }
        std::unordered_set<const PreparedPipeline *> masked_pipelines;
        for (const auto &[key, pipeline] : pipelines) {
            if (key.bundle == masked_depth_bundle || key.bundle == masked_shadow_bundle) {
                masked_pipelines.insert(&pipeline);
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
                          : (masked_pipelines.count(draw.pipeline) != 0 ? mask_sets.count(draw.material) != 0
                                                                        : draw.material == nullptr);
                if (pass_pipelines[pass].count(draw.pipeline) == 0) {
                    return Err(std::string("a ") + pass_labels[pass] + " draw uses a pipeline of another pass");
                }
                if (geometry_sets.count(draw.geometry) == 0 || live_instances.count(draw.instances) == 0 ||
                    !material_live) {
                    return Err("a recorded draw lacks a live geometry, instance, material or mask set");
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
                         const ShadowSettings &shadows)
    : state_(std::make_unique<State>()) {
    state_->scene = &scene;
    state_->geometry = &geometry;
    state_->materials = &materials;
    state_->shadow_settings = shadows;
    state_->resources = std::make_unique<material::AssetMaterialResourceResolver>(backend::Runtime::rhiDevice());
}

ScenePasses::~ScenePasses() = default;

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

} // namespace vernon::render

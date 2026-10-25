#include "render/frame/scene_passes.h"

#include "asset/asset_service.h"
#include "backends/runtime.h"
#include "render/frame/device_buffer.h"
#include "render/frame/frame_values.h"
#include "render/frame/geometry_kind_passes.h"
#include "render/frame/mesh_geometry_passes.h"
#include "render/material/asset/material_binding.h"
#include "render/scene/mesh_geometry.h"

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

constexpr const char *object_group = "object_data.";
constexpr const char *material_group = "material.";
constexpr const char *cascade_group = "cascade.";
constexpr const char *object_constants = "object_data.constants";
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

Result<std::vector<u8>, std::string> objectConstants(const program::ProgramParameter &parameter,
                                                     const RenderProxy &proxy) {
    const ProxyTransform &transform = proxy.transform;
    const Eigen::Matrix3f linear = transform.rotation.toRotationMatrix() * transform.scale.asDiagonal();
    const Eigen::Matrix3f normal = transform.rotation.toRotationMatrix() * transform.scale.cwiseInverse().asDiagonal();
    auto [high, low] = splitHighLow(transform.translation);
    const u32 object_id = (hasFlags(proxy.flags, ProxyFlags::Selectable) ? proxy.handle.index + 1 : 0) |
                          (hasFlags(proxy.flags, ProxyFlags::Selected) ? selected_object_bit : 0);
    const f64 receive_shadows = hasFlags(proxy.flags, ProxyFlags::ReceiveShadow) ? 1.0 : 0.0;
    return packStruct(parameter, {{"origin_high", std::move(high)},
                                  {"origin_low", std::move(low)},
                                  {"rotation_scale", paddedRowMajor(linear)},
                                  {"normal_matrix", paddedRowMajor(normal)},
                                  {"object_id", {static_cast<f64>(object_id)}},
                                  {"receive_shadows", {receive_shadows}}});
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

/// Gribb-Hartmann planes of a clip-space frustum (OpenGL depth range, which also contains a zero-to-one range).
std::array<Eigen::Vector4f, 6> frustumPlanes(const Eigen::Matrix4f &view_projection) {
    const Eigen::Vector4f x = view_projection.row(0);
    const Eigen::Vector4f y = view_projection.row(1);
    const Eigen::Vector4f z = view_projection.row(2);
    const Eigen::Vector4f w = view_projection.row(3);
    return {w + x, w - x, w + y, w - y, w + z, w - z};
}

bool intersects(const std::array<Eigen::Vector4f, 6> &planes, const Eigen::Vector3f &center,
                const Eigen::Vector3f &extent) {
    return std::all_of(planes.begin(), planes.end(), [&](const Eigen::Vector4f &plane) {
        const Eigen::Vector3f normal = plane.head<3>();
        return normal.dot(center) + normal.cwiseAbs().dot(extent) + plane.w() >= 0.0F;
    });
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

    /// One section in one pass. Sets are named, not held: their mirrors hold them through the frame that collects the
    /// draw, and the pass's recording holds those of the draws it was recorded from, so no other set shares their
    /// addresses while a recorded draw is compared. In the shadow and depth passes the material slot holds the mask
    /// set, null for opaque sections.
    struct Draw {
        const PreparedPipeline *pipeline{};
        const program::ProgramSealedBindingSet *material{};
        const program::ProgramSealedBindingSet *geometry{};
        const program::ProgramSealedBindingSet *object{};
        /// The geometry's `surfaceData` in the color passes; null in the other passes.
        const program::ProgramSealedBindingSet *geometry_data{};
        program::ProgramIndexedDraw indexed;
        /// The debug group of the material instance in the color passes; null in the other passes.
        const std::string *group{};
        /// The cascade a shadow pass draw renders into; null in the other passes.
        const ShadowTile *tile{};
        /// Translucent pass only: the squared distance from the camera to the proxy's bounds center, and
        /// (proxy slot << 32 | section), which orders sections of equal distance.
        f64 distance{};
        u64 sequence{};
    };

    /// Farthest first, so each blended surface composites over everything behind it.
    static bool backToFront(const Draw &left, const Draw &right) {
        return std::make_tuple(-left.distance, left.sequence) < std::make_tuple(-right.distance, right.sequence);
    }

    /// Equal sequences of such draws record equal commands but for the draws' values, which `setDraw` replaces.
    static bool sameStructure(const Draw &left, const Draw &right) {
        return left.pipeline == right.pipeline && left.material == right.material && left.geometry == right.geometry &&
               left.object == right.object && left.geometry_data == right.geometry_data && left.group == right.group &&
               left.tile == right.tile && program::sameIndexRange(left.indexed.index, right.indexed.index);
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

    std::map<PipelineKey, PreparedPipeline> pipelines;
    // Made when a row of the kind is first mirrored. Declared before `geometry_mirror`, whose row mirrors may refer to
    // their kind's state, so it is destroyed after them.
    std::map<GeometryKindId, KindState> kind_states;
    std::vector<Option<GeometryMirror>> geometry_mirror;
    std::vector<Option<MaterialMirror>> material_mirror;
    std::vector<SealedSet> object_sets;
    // One per cascade of the settings; draws point into it, so it is never resized after link.
    std::vector<ShadowTile> shadow_tiles;
    CascadedShadows cascades;
    // Scratch of each frame: its draws, compared with `recorded` before the pass records them.
    std::array<std::vector<Draw>, scene_pass_count> collected;
    // None until the pass records, and after a frame fails to prepare.
    std::array<Option<RecordedPass>, scene_pass_count> recorded;
    // Scratch of collectDraws: the mirror of each section of the proxy being collected.
    std::vector<MaterialMirror *> section_materials;

    std::unique_ptr<material::AssetMaterialResourceResolver> resources;
    // The color passes' placeholders; null for the shadow and depth passes, which have no `material.*` parameters.
    std::array<MaterialInstanceTable::Instance, scene_pass_count> placeholder_materials;
    MeshBuffers placeholder_mesh;
    SceneTelemetry telemetry;

    std::vector<Draw> &passDraws(ScenePass pass) { return collected[index(pass)]; }

    /// The draws the pass's recording was recorded from; none before it records.
    const std::vector<Draw> &recordedDraws(ScenePass pass) const {
        static const std::vector<Draw> none;
        const Option<RecordedPass> &entry = recorded[index(pass)];
        return entry ? entry->draws : none;
    }

    GraphPass graphPass(ScenePass pass) const { return passes[index(pass)]; }

    const PreparedPipeline &depthPassPipeline() const {
        return pipelines.at({ScenePass::Depth, depth_bundle, staticMeshKind()});
    }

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

    void countInstanceUpload() override { ++telemetry.instance_uploads; }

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
        shadow_map = builder.createTexture({"shadow_map", TextureDimension::Texture2D, TextureFormat::D32Float,
                                            std::array<u32, 3>{shadow_atlas.extent[0], shadow_atlas.extent[1], 1},
                                            TextureLifetime::Frame, true});
        // Per-draw groups bind placeholders that every draw's sets override (frame_graph.md section 8, decision 1).
        const PlaceholderBinder geometry_placeholder =
            [this](program::ProgramBindingSet &bindings, const program::ProgramExecutable &,
                   const std::string &prefix) { return placeholder_mesh.bind(bindings, prefix, mesh_geometry_group); };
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
            declared.perDraw(mesh_geometry_group, geometry_placeholder).perDraw(object_group).value("view");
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
        // The passes' own variants: object sets and placeholders are sealed and shaped against them.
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
        // Every proxy gets its object set now, so the pending delta carries nothing the mirrors lack.
        for (const RenderProxy &proxy : scene->proxies()) {
            auto bound = bindObject(proxy);
            if (!bound) {
                return bound;
            }
        }
        (void)scene->consumeDelta();
        return synchronizeTables();
    }

    Result<Unit, std::string> bindObject(const RenderProxy &proxy) {
        const PreparedPipeline &pipeline = depthPassPipeline();
        const program::ProgramParameter *parameter = pipeline.program->findParameter(object_constants);
        if (parameter == nullptr) {
            return Err("depth Program has no object constants");
        }
        auto constants = objectConstants(*parameter, proxy);
        if (!constants) {
            return Err(std::move(constants).unwrap_err());
        }
        program::ProgramBindingSet set(pipeline.program);
        auto bound = set.bindValue(object_constants, constants.unwrap().data(), constants.unwrap().size());
        if (!bound) {
            return bound;
        }
        auto sealed = sealSet(set, pipeline);
        if (!sealed) {
            return Err(std::move(sealed).unwrap_err());
        }
        if (object_sets.size() <= proxy.handle.index) {
            object_sets.resize(proxy.handle.index + 1);
        }
        object_sets[proxy.handle.index] = std::move(sealed).unwrap();
        ++telemetry.object_set_builds;
        return Ok(unit);
    }

    /// Object sets depend only on the transform and the selectable flag: geometry and materials are separate sets.
    Result<Unit, std::string> consumeScene() {
        const RenderSceneDelta delta = scene->consumeDelta();
        for (const u32 slot : delta.removed_slots) {
            if (slot < object_sets.size()) {
                object_sets[slot].reset();
            }
            for (auto &[kind, entry] : kind_states) {
                entry.state->removeProxy(slot);
            }
        }
        for (const ProxyUpdate &update : delta.updated) {
            if (!hasDirty(update.dirty, ProxyDirty::Added) && !hasDirty(update.dirty, ProxyDirty::Transform) &&
                !hasDirty(update.dirty, ProxyDirty::Flags)) {
                continue;
            }
            const ConstOptionRef<RenderProxy> proxy = scene->find(update.handle);
            if (!proxy) {
                return Err("scene delta updates a proxy the scene does not hold");
            }
            auto bound = bindObject(proxy->get());
            if (!bound) {
                return bound;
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

    template <typename Mirror, typename Table, typename Build>
    static Result<Unit, std::string> synchronize(std::vector<Option<Mirror>> &mirror, const Table &table,
                                                 Build &&build) {
        mirror.resize(std::max(mirror.size(), table.slotCapacity()));
        for (Option<Mirror> &entry : mirror) {
            if (entry && !table.contains(entry->handle)) {
                entry.reset();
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
        auto geometry_synced = synchronize(geometry_mirror, *geometry,
                                           [this](const GeometryTable::Row &row) { return mirrorGeometry(row); });
        if (!geometry_synced) {
            return geometry_synced;
        }
        auto written = writeDynamicGeometry();
        if (!written) {
            return written;
        }
        return synchronize(material_mirror, *materials,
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

    /// The shadow, depth and forward passes draw every candidate whatever the view, and culling only sets a culled
    /// draw's instance count to 0, so their draws keep their structure until the scene changes and the passes replace
    /// only the instance counts that change. Translucent draws are ordered by the view, so that pass draws only the
    /// visible ones.
    Result<Unit, std::string> collectDraws(const FrameView &view) {
        for (std::vector<Draw> &pass_draws : collected) {
            pass_draws.clear();
        }
        const auto planes = frustumPlanes(view.viewProjection());
        const auto culled = [](program::ProgramIndexedDraw draw, bool drawn) {
            if (!drawn) {
                draw.instance_count = 0;
            }
            return draw;
        };
        for (const RenderProxy &proxy : scene->proxies()) {
            if (!hasFlags(proxy.flags, ProxyFlags::Visible)) {
                continue;
            }
            const Eigen::Vector3d offset = proxy.world_bounds.center - view.position;
            const bool in_view = intersects(planes, offset.cast<f32>(), proxy.world_bounds.extent);
            if (!in_view) {
                ++telemetry.view_culled_proxies;
            }
            if (!geometry->contains(proxy.geometry)) {
                return Err("render proxy references a geometry that is not in the geometry table");
            }
            const GeometryMirror &mesh = *geometry_mirror[proxy.geometry.index];
            if (mesh.sections.size() != proxy.sections.count) {
                return Err("render proxy section count differs from its geometry's sections");
            }
            if (proxy.handle.index >= object_sets.size() || object_sets[proxy.handle.index] == nullptr) {
                return Err("render proxy has no object set; the scene delta was consumed elsewhere");
            }
            const program::ProgramSealedBindingSet *object = object_sets[proxy.handle.index].get();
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
            // Blended sections cast no shadow, so they must not pull the cascades' near planes either. Casters
            // outside the view still shadow what it sees.
            const bool casts = hasFlags(proxy.flags, ProxyFlags::CastShadow) && has_opaque_section;
            std::array<bool, max_shadow_cascades> casts_into{};
            if (casts) {
                for (usize cascade = 0; cascade < cascades.cascades.size(); ++cascade) {
                    casts_into[cascade] = cascades.castsInto(cascades.cascades[cascade], proxy.world_bounds);
                    if (casts_into[cascade]) {
                        cascades.includeCaster(cascade, proxy.world_bounds);
                    }
                }
            }
            for (u32 section = 0; section < proxy.sections.count; ++section) {
                MaterialMirror &material = *section_materials[section];
                const program::ProgramIndexedDraw indexed = mesh.row->draw(mesh.sections[section]);
                const std::string *group = &material.instance->id().string();
                if (colorPass(material.instance->material().blend()).pass == ScenePass::Translucent) {
                    if (in_view) {
                        auto blended = sectionPipeline(material, mesh.kind, ScenePass::Translucent);
                        if (!blended) {
                            return Err(std::move(blended).unwrap_err());
                        }
                        passDraws(ScenePass::Translucent)
                            .push_back({blended.unwrap(), material.set.get(), geometry_set, object, surface_data,
                                        indexed, group, nullptr, offset.squaredNorm(),
                                        (static_cast<u64>(proxy.handle.index) << 32U) | section});
                    }
                    continue;
                }
                if (casts) {
                    // The mask set is sealed for the masked depth pipeline; the masked shadow Program reads the same
                    // `opacity_mask.*` endpoints, so it serves that pipeline too.
                    auto shadow = sectionPipeline(material, mesh.kind, ScenePass::Shadow);
                    if (!shadow) {
                        return Err(std::move(shadow).unwrap_err());
                    }
                    for (usize cascade = 0; cascade < cascades.cascades.size(); ++cascade) {
                        passDraws(ScenePass::Shadow)
                            .push_back({shadow.unwrap(), material.mask.get(), geometry_set, object, nullptr,
                                        culled(indexed, casts_into[cascade]), nullptr, &shadow_tiles[cascade]});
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
                passDraws(ScenePass::Depth)
                    .push_back(
                        {depth.unwrap(), material.mask.get(), geometry_set, object, nullptr, culled(indexed, in_view)});
                passDraws(ScenePass::Forward)
                    .push_back({forward.unwrap(), material.set.get(), geometry_set, object, surface_data,
                                culled(indexed, in_view), group});
            }
        }
        // Shadow draws group by tile first: each tile switch sets the viewport and scissor.
        for (const ScenePass pass : {ScenePass::Shadow, ScenePass::Depth, ScenePass::Forward}) {
            std::sort(passDraws(pass).begin(), passDraws(pass).end(), [](const Draw &left, const Draw &right) {
                return std::make_tuple(left.tile, left.pipeline, left.material, left.geometry) <
                       std::make_tuple(right.tile, right.pipeline, right.material, right.geometry);
            });
        }
        std::sort(passDraws(ScenePass::Translucent).begin(), passDraws(ScenePass::Translucent).end(), backToFront);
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
                draw.material, draw.geometry, draw.geometry_data, draw.object,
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
    }

    Result<Unit, std::string> prepareDraws(const FrameInputs &inputs) {
        // Removals and object sets come first: draws are collected from the mirrors these steps bring up to date.
        auto consumed = consumeScene();
        if (!consumed) {
            return consumed;
        }
        auto synchronized = synchronizeTables();
        if (!synchronized) {
            return synchronized;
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
        std::unordered_set<const program::ProgramSealedBindingSet *> live_objects;
        for (const SealedSet &set : object_sets) {
            if (set != nullptr) {
                live_objects.insert(set.get());
            }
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
                draw.tile >= shadow_tiles.data() + cascades.cascades.size()) {
                return Err("a shadow draw renders into no cascade of the last frame");
            }
        }
        // A draw missing a set would silently draw a placeholder (decision 1), so coverage is checked here.
        if (recordedDraws(ScenePass::Depth).size() != recordedDraws(ScenePass::Forward).size()) {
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
                if (geometry_sets.count(draw.geometry) == 0 || live_objects.count(draw.object) == 0 || !material_live) {
                    return Err("a recorded draw lacks a live geometry, object, material or mask set");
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

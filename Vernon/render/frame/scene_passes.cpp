#include "render/frame/scene_passes.h"

#include "asset/asset_service.h"
#include "backends/runtime.h"
#include "render/frame/device_buffer.h"
#include "render/frame/frame_values.h"
#include "render/material/asset/material_binding.h"

#include <algorithm>
#include <map>
#include <tuple>
#include <unordered_set>
#include <utility>
#include <vector>

namespace vernon::render {
namespace {

using Sealed = std::shared_ptr<const program::ProgramSealedBindingSet>;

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

constexpr const char *geometry_group = "geometry.";
// The static mesh the SkinnedMesh binding group nests.
constexpr const char *skinned_mesh_group = "geometry.mesh.";
constexpr const char *object_group = "object_data.";
constexpr const char *material_group = "material.";
constexpr const char *cascade_group = "cascade.";
constexpr const char *object_constants = "object_data.constants";
constexpr const char *cascade_constants = "cascade.constants";
constexpr const char *mask_constants = "opacity_mask.constants";

std::string_view geometryIdentity(GeometryKind kind) {
    switch (kind) {
    case GeometryKind::StaticMesh:
        return material::static_mesh_geometry;
    case GeometryKind::SkinnedMesh:
        return material::skinned_mesh_geometry;
    }
    return {};
}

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

Result<program::ProgramVariant, std::string> programVariant(GeometryKind kind, const std::string *surface) {
    program::ProgramVariant variant;
    auto geometry_set = variant.set("GEOMETRY", program::ProgramTypeValue{std::string(geometryIdentity(kind))});
    if (!geometry_set) {
        return Err(std::move(geometry_set).unwrap_err());
    }
    if (surface != nullptr) {
        auto surface_set = variant.set("MATERIAL", program::ProgramTypeValue{*surface});
        if (!surface_set) {
            return Err(std::move(surface_set).unwrap_err());
        }
    }
    return Ok(std::move(variant));
}

/// Device streams of one mesh, bound under `group` (`geometry.`, or the nested mesh of a skinned one) after the pass's
/// binding `prefix`.
struct MeshBuffers {
    std::shared_ptr<DeviceBuffer> positions;
    std::shared_ptr<DeviceBuffer> normals;
    std::shared_ptr<DeviceBuffer> tangents;
    std::shared_ptr<DeviceBuffer> uvs;
    std::shared_ptr<DeviceBuffer> indices;
    u64 vertices{};
    u64 index_count{};

    static Result<MeshBuffers, std::string> create(const StaticMeshData &mesh) {
        MeshBuffers buffers;
        buffers.vertices = mesh.vertexCount();
        buffers.index_count = mesh.indices.size();
        auto positions = upload(mesh.positions);
        auto normals = upload(mesh.normals);
        auto tangents = upload(mesh.tangents);
        auto uvs = upload(mesh.uvs);
        auto indices = upload(mesh.indices);
        for (auto *created : {&positions, &normals, &tangents, &uvs}) {
            if (!*created) {
                return Err(std::move(*created).unwrap_err());
            }
        }
        if (!indices) {
            return Err(std::move(indices).unwrap_err());
        }
        buffers.positions = std::move(positions).unwrap();
        buffers.normals = std::move(normals).unwrap();
        buffers.tangents = std::move(tangents).unwrap();
        buffers.uvs = std::move(uvs).unwrap();
        buffers.indices = std::move(indices).unwrap();
        return Ok(std::move(buffers));
    }

    Result<Unit, std::string> bind(program::ProgramBindingSet &bindings, const program::ProgramExecutable &program,
                                   const std::string &prefix, const std::string &group,
                                   const GeometrySection &section) const {
        const program::ProgramParameter *range = program.findParameter(group + "index_range");
        if (range == nullptr) {
            return Err("geometry Program has no index range under " + group);
        }
        auto packed = packStruct(*range, {{"first_index", {static_cast<f64>(section.first_index)}},
                                          {"base_vertex", {static_cast<f64>(section.base_vertex)}}});
        if (!packed) {
            return Err(std::move(packed).unwrap_err());
        }
        const std::string bound_group = prefix + group;
        for (auto bound :
             {bindings.bindValue(bound_group + "index_range", packed.unwrap().data(), packed.unwrap().size()),
              bindings.bind(bound_group + "positions", table(positions, VERNON_DATA_F32, {vertices, 3})),
              bindings.bind(bound_group + "normals", table(normals, VERNON_DATA_F32, {vertices, 3})),
              bindings.bind(bound_group + "tangents", table(tangents, VERNON_DATA_F32, {vertices, 4})),
              bindings.bind(bound_group + "uvs", table(uvs, VERNON_DATA_F32, {vertices, 2})),
              bindings.bind(bound_group + "indices", table(indices, VERNON_DATA_U32, {index_count}))}) {
            if (!bound) {
                return bound;
            }
        }
        return Ok(unit);
    }
};

/// Device joint influences of one skinned mesh.
struct SkinBuffers {
    std::shared_ptr<DeviceBuffer> joints;
    std::shared_ptr<DeviceBuffer> weights;

    static Result<SkinBuffers, std::string> create(const SkinStreams &skin) {
        auto joints = upload(skin.joints);
        if (!joints) {
            return Err(std::move(joints).unwrap_err());
        }
        auto weights = upload(skin.weights);
        if (!weights) {
            return Err(std::move(weights).unwrap_err());
        }
        return Ok(SkinBuffers{std::move(joints).unwrap(), std::move(weights).unwrap()});
    }
};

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
        auto resolved = resources.image(image.texture);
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
    auto image = resources.image(mask.texture);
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

struct ScenePasses::State {
    struct PipelineKey {
        ScenePass pass{};
        std::string bundle;
        GeometryKind kind{};

        friend bool operator<(const PipelineKey &left, const PipelineKey &right) {
            return std::tie(left.pass, left.bundle, left.kind) < std::tie(right.pass, right.bundle, right.kind);
        }
    };

    using PreparedPipeline = ConformedProgram;

    struct GeometryMirror {
        GeometryHandle handle;
        u64 revision{};
        GeometryKind kind{};
        std::vector<GeometrySection> sections;
        u32 joint_count{};
        MeshBuffers buffers;
        /// Present exactly for skinned meshes.
        Option<SkinBuffers> skin;
        /// Static meshes only: a skinned mesh's sets also bind its proxy's pose, so they live in `PoseMirror`.
        std::vector<Sealed> section_sets;
    };

    /// The bones and per-section geometry sets of one skinned proxy, current while its pose, geometry handle and
    /// geometry revision are the ones recorded here.
    struct PoseMirror {
        std::shared_ptr<const SkinPose> pose;
        GeometryHandle geometry;
        u64 geometry_revision{};
        std::shared_ptr<DeviceBuffer> bones;
        std::vector<Sealed> section_sets;
    };

    struct MaterialMirror {
        MaterialInstanceHandle handle;
        u64 revision{};
        MaterialInstanceTable::Instance instance;
        // The StaticMesh pipeline of the blend's color pass, which `set` is sealed against.
        const PreparedPipeline *pipeline{};
        Sealed set;
        // The `opacity_mask.*` set of the masked depth pipeline; null unless the blend is Masked.
        Sealed mask;
    };

    /// The atlas tile of one cascade and the set selecting its caster matrix.
    struct ShadowTile {
        Sealed set;
        std::array<u32, 4> viewport{};
    };

    /// One section in one pass. In the shadow and depth passes the material slot holds the mask set, null for opaque
    /// sections.
    struct Draw {
        const PreparedPipeline *pipeline{};
        Sealed material;
        Sealed geometry;
        Sealed object;
        u32 vertices{};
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
    std::vector<Option<GeometryMirror>> geometry_mirror;
    std::vector<Option<MaterialMirror>> material_mirror;
    std::vector<Sealed> object_sets;
    // By proxy slot, like `object_sets`.
    std::vector<Option<PoseMirror>> pose_mirror;
    // One per cascade of the settings; draws point into it, so it is never resized after link.
    std::vector<ShadowTile> shadow_tiles;
    CascadedShadows cascades;
    std::array<std::vector<Draw>, scene_pass_count> draws;
    // Scratch of collectDraws: the mirror of each section of the proxy being collected.
    std::vector<const MaterialMirror *> section_materials;

    std::unique_ptr<material::AssetMaterialResourceResolver> resources;
    // The color passes' placeholders; null for the shadow and depth passes, which have no `material.*` parameters.
    std::array<MaterialInstanceTable::Instance, scene_pass_count> placeholder_materials;
    MeshBuffers placeholder_mesh;
    SceneTelemetry telemetry;

    std::vector<Draw> &passDraws(ScenePass pass) { return draws[index(pass)]; }

    const std::vector<Draw> &passDraws(ScenePass pass) const { return draws[index(pass)]; }

    GraphPass graphPass(ScenePass pass) const { return passes[index(pass)]; }

    const PreparedPipeline &depthPassPipeline() const {
        return pipelines.at({ScenePass::Depth, depth_bundle, GeometryKind::StaticMesh});
    }

    Result<const PreparedPipeline *, std::string> prepare(ScenePass pass, const std::string &bundle, GeometryKind kind,
                                                          const std::string *surface) {
        const PipelineKey key{pass, bundle, kind};
        if (const auto found = pipelines.find(key); found != pipelines.end()) {
            return Ok<const PreparedPipeline *>(&found->second);
        }
        auto variant = programVariant(kind, surface);
        if (!variant) {
            return Err(std::move(variant).unwrap_err());
        }
        auto conformed = conformProgram(*graph, graphPass(pass), bundle, std::move(variant).unwrap());
        if (!conformed) {
            return Err("geometry " + std::string(geometryIdentity(kind)) + ": " + conformed.unwrap_err());
        }
        ++telemetry.pipeline_builds;
        const auto inserted = pipelines.emplace(key, std::move(conformed).unwrap());
        return Ok<const PreparedPipeline *>(&inserted.first->second);
    }

    Result<const PreparedPipeline *, std::string> depthPipeline(GeometryKind kind) {
        return prepare(ScenePass::Depth, depth_bundle, kind, nullptr);
    }

    Result<const PreparedPipeline *, std::string> maskedDepthPipeline(GeometryKind kind) {
        return prepare(ScenePass::Depth, masked_depth_bundle, kind, nullptr);
    }

    Result<const PreparedPipeline *, std::string> shadowPipeline(GeometryKind kind) {
        return prepare(ScenePass::Shadow, shadow_bundle, kind, nullptr);
    }

    Result<const PreparedPipeline *, std::string> maskedShadowPipeline(GeometryKind kind) {
        return prepare(ScenePass::Shadow, masked_shadow_bundle, kind, nullptr);
    }

    Result<const PreparedPipeline *, std::string> colorPipeline(const material::Material &material, GeometryKind kind) {
        return prepare(colorPass(material.blend()).pass, colorBundle(material), kind, &material.surface());
    }

    static Result<Sealed, std::string> seal(const program::ProgramBindingSet &set, const PreparedPipeline &pipeline) {
        auto sealed = set.seal(pipeline.pipeline);
        if (!sealed) {
            return Err(std::move(sealed).unwrap_err());
        }
        return Ok(Sealed(std::move(sealed).unwrap()));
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
        auto variant = programVariant(GeometryKind::StaticMesh, material != nullptr ? &material->surface() : nullptr);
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
        StaticMeshData mesh;
        mesh.positions = {0.0F, 0.0F, 0.0F};
        mesh.normals = {0.0F, 0.0F, 1.0F};
        mesh.tangents = {1.0F, 0.0F, 0.0F, 1.0F};
        mesh.uvs = {0.0F, 0.0F};
        mesh.indices = {0};
        auto buffers = MeshBuffers::create(mesh);
        if (!buffers) {
            return Err(std::move(buffers).unwrap_err());
        }
        placeholder_mesh = std::move(buffers).unwrap();
        shadow_map = builder.createTexture({"shadow_map", TextureDimension::Texture2D, TextureFormat::D32Float,
                                            std::array<u32, 3>{shadow_atlas.extent[0], shadow_atlas.extent[1], 1},
                                            TextureLifetime::Frame, true});
        // Per-draw groups bind placeholders that every draw's sets override (frame_graph.md section 8, decision 1).
        const PlaceholderBinder geometry_placeholder = [this](program::ProgramBindingSet &bindings,
                                                              const program::ProgramExecutable &program,
                                                              const std::string &prefix) {
            return placeholder_mesh.bind(bindings, program, prefix, geometry_group, {});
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
            declared.perDraw(geometry_group, geometry_placeholder).perDraw(object_group).value("view");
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
            auto sealed = seal(set, pipeline);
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
        auto depth = depthPipeline(GeometryKind::StaticMesh);
        if (!depth) {
            return Err(std::move(depth).unwrap_err());
        }
        for (const ScenePass pass : {ScenePass::Forward, ScenePass::Translucent}) {
            auto color = colorPipeline(placeholder_materials[index(pass)]->material(), GeometryKind::StaticMesh);
            if (!color) {
                return Err(std::move(color).unwrap_err());
            }
        }
        auto shadow = shadowPipeline(GeometryKind::StaticMesh);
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
        auto sealed = seal(set, pipeline);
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
            if (slot < pose_mirror.size()) {
                pose_mirror[slot].reset();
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

    Result<GeometryMirror, std::string> mirrorGeometry(const GeometryTable::Row &row) {
        auto pipeline = depthPipeline(row.value.kind);
        if (!pipeline) {
            return Err(std::move(pipeline).unwrap_err());
        }
        auto buffers = MeshBuffers::create(*row.value.mesh);
        if (!buffers) {
            return Err(std::move(buffers).unwrap_err());
        }
        GeometryMirror mirror{row.handle,
                              row.revision,
                              row.value.kind,
                              row.value.sections,
                              row.value.jointCount(),
                              std::move(buffers).unwrap(),
                              none,
                              {}};
        ++telemetry.geometry_uploads;
        if (row.value.skin != nullptr) {
            auto skin = SkinBuffers::create(*row.value.skin);
            if (!skin) {
                return Err(std::move(skin).unwrap_err());
            }
            mirror.skin = std::move(skin).unwrap();
            return Ok(std::move(mirror));
        }
        // One set per section, sealed for the depth pipeline; every color pipeline of the kind reads the same
        // `geometry.*` endpoints, so it serves them too.
        for (const GeometrySection &section : row.value.sections) {
            program::ProgramBindingSet set(pipeline.unwrap()->program);
            auto bound = mirror.buffers.bind(set, *pipeline.unwrap()->program, "", geometry_group, section);
            if (!bound) {
                return Err(std::move(bound).unwrap_err());
            }
            auto sealed = seal(set, *pipeline.unwrap());
            if (!sealed) {
                return Err(std::move(sealed).unwrap_err());
            }
            mirror.section_sets.push_back(std::move(sealed).unwrap());
        }
        return Ok(std::move(mirror));
    }

    /// A new bones buffer per pose: the sets retain the old one until the frames that read it retire.
    Result<PoseMirror, std::string> mirrorPose(const RenderProxy &proxy, const GeometryMirror &mesh) {
        if (proxy.pose == nullptr || proxy.pose->jointCount() < mesh.joint_count) {
            return Err("skinned render proxy needs a pose of at least " + std::to_string(mesh.joint_count) + " joints");
        }
        auto pipeline = depthPipeline(GeometryKind::SkinnedMesh);
        if (!pipeline) {
            return Err(std::move(pipeline).unwrap_err());
        }
        auto bones = upload(proxy.pose->bones);
        if (!bones) {
            return Err(std::move(bones).unwrap_err());
        }
        PoseMirror mirror{proxy.pose, proxy.geometry, mesh.revision, std::move(bones).unwrap(), {}};
        const program::ProgramExecutable &program = *pipeline.unwrap()->program;
        const u64 vertices = mesh.buffers.vertices;
        for (const GeometrySection &section : mesh.sections) {
            program::ProgramBindingSet set(pipeline.unwrap()->program);
            auto bound = mesh.buffers.bind(set, program, "", skinned_mesh_group, section);
            if (!bound) {
                return Err(std::move(bound).unwrap_err());
            }
            for (auto skin_bound :
                 {set.bind("geometry.joints", table(mesh.skin->joints, VERNON_DATA_U32, {vertices, 4})),
                  set.bind("geometry.weights", table(mesh.skin->weights, VERNON_DATA_F32, {vertices, 4})),
                  set.bind("geometry.bones", table(mirror.bones, VERNON_DATA_F32, {proxy.pose->jointCount(), 4, 4}))}) {
                if (!skin_bound) {
                    return Err(std::move(skin_bound).unwrap_err());
                }
            }
            auto sealed = seal(set, *pipeline.unwrap());
            if (!sealed) {
                return Err(std::move(sealed).unwrap_err());
            }
            mirror.section_sets.push_back(std::move(sealed).unwrap());
        }
        ++telemetry.pose_uploads;
        return Ok(std::move(mirror));
    }

    /// The per-section geometry sets `proxy` draws with, bringing its pose mirror up to date first if it is skinned.
    Result<const std::vector<Sealed> *, std::string> sectionSets(const RenderProxy &proxy, const GeometryMirror &mesh) {
        if (mesh.kind != GeometryKind::SkinnedMesh) {
            if (proxy.pose != nullptr) {
                return Err("render proxy poses a geometry that is not skinned");
            }
            return Ok<const std::vector<Sealed> *>(&mesh.section_sets);
        }
        if (pose_mirror.size() <= proxy.handle.index) {
            pose_mirror.resize(proxy.handle.index + 1);
        }
        Option<PoseMirror> &entry = pose_mirror[proxy.handle.index];
        if (!entry || entry->pose != proxy.pose || entry->geometry != proxy.geometry ||
            entry->geometry_revision != mesh.revision) {
            auto mirrored = mirrorPose(proxy, mesh);
            if (!mirrored) {
                return Err(std::move(mirrored).unwrap_err());
            }
            entry = std::move(mirrored).unwrap();
        }
        return Ok<const std::vector<Sealed> *>(&entry->section_sets);
    }

    Result<MaterialMirror, std::string> mirrorMaterial(const MaterialInstanceTable::Row &row) {
        MaterialMirror mirror{row.handle, row.revision, row.value, nullptr, nullptr, nullptr};
        const material::Material &material = row.value->material();
        auto pipeline = colorPipeline(material, GeometryKind::StaticMesh);
        if (!pipeline) {
            return Err(std::move(pipeline).unwrap_err());
        }
        program::ProgramBindingSet set(pipeline.unwrap()->program);
        auto bound = bindMaterial(set, *pipeline.unwrap()->program, *row.value, "", *resources);
        if (!bound) {
            return Err(std::move(bound).unwrap_err());
        }
        auto sealed = seal(set, *pipeline.unwrap());
        if (!sealed) {
            return Err(std::move(sealed).unwrap_err());
        }
        mirror.pipeline = pipeline.unwrap();
        mirror.set = std::move(sealed).unwrap();
        if (material.blend() == material::MaterialBlend::Masked) {
            // Only the prepass discards; forward tests EQUAL against its depth and so shades the kept pixels only.
            auto masked = maskedDepthPipeline(GeometryKind::StaticMesh);
            if (!masked) {
                return Err(std::move(masked).unwrap_err());
            }
            program::ProgramBindingSet mask_set(masked.unwrap()->program);
            auto mask_bound = bindOpacityMask(mask_set, *masked.unwrap()->program, *material.opacityMask(), *resources);
            if (!mask_bound) {
                return Err("material " + row.value->id().string() + ": " + mask_bound.unwrap_err());
            }
            auto mask_sealed = seal(mask_set, *masked.unwrap());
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

    Result<Unit, std::string> synchronizeTables() {
        auto geometry_synced = synchronize(geometry_mirror, *geometry,
                                           [this](const GeometryTable::Row &row) { return mirrorGeometry(row); });
        if (!geometry_synced) {
            return geometry_synced;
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

    Result<Unit, std::string> collectDraws(const FrameView &view) {
        for (std::vector<Draw> &pass_draws : draws) {
            pass_draws.clear();
        }
        const auto planes = frustumPlanes(view.viewProjection());
        for (const RenderProxy &proxy : scene->proxies()) {
            if (!hasFlags(proxy.flags, ProxyFlags::Visible)) {
                continue;
            }
            const Eigen::Vector3d offset = proxy.world_bounds.center - view.position;
            const bool in_view = intersects(planes, offset.cast<f32>(), proxy.world_bounds.extent);
            if (!in_view) {
                ++telemetry.view_culled_proxies;
                if (!hasFlags(proxy.flags, ProxyFlags::CastShadow)) {
                    continue;
                }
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
            const Sealed &object = object_sets[proxy.handle.index];
            auto geometry_sets = sectionSets(proxy, mesh);
            if (!geometry_sets) {
                return Err(std::move(geometry_sets).unwrap_err());
            }
            section_materials.clear();
            bool has_opaque_section = false;
            for (u32 section = 0; section < proxy.sections.count; ++section) {
                const MaterialInstanceHandle handle = *scene->sectionMaterial(proxy.handle, section);
                if (!materials->contains(handle)) {
                    return Err("render proxy section references a material instance that is not in the table");
                }
                const MaterialMirror &material = *material_mirror[handle.index];
                section_materials.push_back(&material);
                has_opaque_section |= colorPass(material.instance->material().blend()).pass == ScenePass::Forward;
            }
            // Blended sections cast no shadow, so they must not pull the cascades' near planes either. Casters
            // outside the view still shadow what it sees.
            std::array<const ShadowTile *, max_shadow_cascades> casts_into{};
            usize cast_count = 0;
            if (hasFlags(proxy.flags, ProxyFlags::CastShadow) && has_opaque_section) {
                for (usize cascade = 0; cascade < cascades.cascades.size(); ++cascade) {
                    if (cascades.castsInto(cascades.cascades[cascade], proxy.world_bounds)) {
                        cascades.includeCaster(cascade, proxy.world_bounds);
                        casts_into[cast_count++] = &shadow_tiles[cascade];
                    }
                }
            }
            for (u32 section = 0; section < proxy.sections.count; ++section) {
                const MaterialMirror &material = *section_materials[section];
                const u32 vertices = mesh.sections[section].index_count;
                const Sealed &geometry_set = (*geometry_sets.unwrap())[section];
                const material::Material &surface = material.instance->material();
                if (colorPass(surface.blend()).pass == ScenePass::Translucent) {
                    if (in_view) {
                        auto blended = colorPipeline(surface, mesh.kind);
                        if (!blended) {
                            return Err(std::move(blended).unwrap_err());
                        }
                        passDraws(ScenePass::Translucent)
                            .push_back({blended.unwrap(), material.set, geometry_set, object, vertices,
                                        &material.instance->id().string(), nullptr, offset.squaredNorm(),
                                        (static_cast<u64>(proxy.handle.index) << 32U) | section});
                    }
                    continue;
                }
                if (cast_count != 0) {
                    // The mask set is sealed for the masked depth pipeline; the masked shadow Program reads the same
                    // `opacity_mask.*` endpoints, so it serves that pipeline too.
                    auto shadow =
                        material.mask != nullptr ? maskedShadowPipeline(mesh.kind) : shadowPipeline(mesh.kind);
                    if (!shadow) {
                        return Err(std::move(shadow).unwrap_err());
                    }
                    for (usize cast = 0; cast < cast_count; ++cast) {
                        passDraws(ScenePass::Shadow)
                            .push_back({shadow.unwrap(), material.mask, geometry_set, object, vertices, nullptr,
                                        casts_into[cast]});
                    }
                }
                if (!in_view) {
                    continue;
                }
                auto depth = material.mask != nullptr ? maskedDepthPipeline(mesh.kind) : depthPipeline(mesh.kind);
                if (!depth) {
                    return Err(std::move(depth).unwrap_err());
                }
                auto forward = colorPipeline(surface, mesh.kind);
                if (!forward) {
                    return Err(std::move(forward).unwrap_err());
                }
                passDraws(ScenePass::Depth).push_back({depth.unwrap(), material.mask, geometry_set, object, vertices});
                passDraws(ScenePass::Forward)
                    .push_back({forward.unwrap(), material.set, geometry_set, object, vertices,
                                &material.instance->id().string()});
            }
        }
        // Shadow draws group by tile first: each tile switch sets the viewport and scissor.
        for (const ScenePass pass : {ScenePass::Shadow, ScenePass::Depth, ScenePass::Forward}) {
            std::sort(passDraws(pass).begin(), passDraws(pass).end(), [](const Draw &left, const Draw &right) {
                return std::make_tuple(left.tile, left.pipeline, left.material.get(), left.geometry.get()) <
                       std::make_tuple(right.tile, right.pipeline, right.material.get(), right.geometry.get());
            });
        }
        std::sort(passDraws(ScenePass::Translucent).begin(), passDraws(ScenePass::Translucent).end(), backToFront);
        return Ok(unit);
    }

    /// A pipeline switch rebinds every set, so no draw depends on which sets the Runtime keeps across the switch.
    static program::ProgramGraphicsRecording record(const std::vector<Draw> &pass_draws) {
        program::ProgramGraphicsRecording recording;
        const PreparedPipeline *pipeline = nullptr;
        const std::string *group = nullptr;
        const ShadowTile *tile = nullptr;
        const Sealed no_set;
        std::array<const program::ProgramSealedBindingSet *, 4> bound{};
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
            const std::array<const Sealed *, 4> sets{&draw.material, &draw.geometry, &draw.object,
                                                     tile != nullptr ? &tile->set : &no_set};
            for (usize slot = 0; slot < sets.size(); ++slot) {
                if (*sets[slot] != nullptr && sets[slot]->get() != bound[slot]) {
                    recording.bindSet(*sets[slot]);
                    bound[slot] = sets[slot]->get();
                }
            }
            recording.draw({draw.vertices});
        }
        if (group != nullptr) {
            recording.popDebugGroup();
        }
        return recording;
    }

    Result<Unit, std::string> prepareFrame(const FrameInputs &inputs) {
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
        auto collected = collectDraws(inputs.view);
        if (!collected) {
            return collected;
        }
        auto shadow_values = updateShadowValues(inputs.lighting.shadows);
        if (!shadow_values) {
            return shadow_values;
        }
        for (usize pass = 0; pass < scene_pass_count; ++pass) {
            auto recorded = graph->record(passes[pass], record(draws[pass]));
            if (!recorded) {
                return recorded;
            }
        }
        return Ok(unit);
    }

    Result<Unit, std::string> validate() const {
        if (graph == nullptr) {
            return Err("scene passes are not linked");
        }
        std::array<std::unordered_set<const PreparedPipeline *>, scene_pass_count> pass_pipelines;
        for (const auto &[key, pipeline] : pipelines) {
            if (pipeline.program == nullptr || pipeline.pipeline == nullptr) {
                return Err("frame pipeline cache holds an unprepared pipeline");
            }
            pass_pipelines[index(key.pass)].insert(&pipeline);
        }
        std::unordered_set<const program::ProgramSealedBindingSet *> geometry_sets;
        for (usize slot = 0; slot < geometry_mirror.size(); ++slot) {
            const Option<GeometryMirror> &entry = geometry_mirror[slot];
            if (!entry) {
                continue;
            }
            const bool skinned = entry->kind == GeometryKind::SkinnedMesh;
            if (entry->handle.index != slot || skinned != entry->skin.has_value() ||
                entry->section_sets.size() != (skinned ? 0 : entry->sections.size()) ||
                entry->buffers.positions == nullptr || entry->buffers.indices == nullptr) {
                return Err("geometry mirror row is inconsistent");
            }
            if (pipelines.count({ScenePass::Depth, depth_bundle, entry->kind}) == 0) {
                return Err("geometry kind has no prepared depth pipeline");
            }
            for (const Sealed &set : entry->section_sets) {
                if (set == nullptr) {
                    return Err("geometry section has no binding set");
                }
                geometry_sets.insert(set.get());
            }
        }
        for (const Option<PoseMirror> &entry : pose_mirror) {
            if (!entry) {
                continue;
            }
            if (entry->pose == nullptr || entry->bones == nullptr) {
                return Err("pose mirror row has no pose or bones");
            }
            for (const Sealed &set : entry->section_sets) {
                if (set == nullptr) {
                    return Err("skinned geometry section has no binding set");
                }
                geometry_sets.insert(set.get());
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
                (masked && pipelines.count({ScenePass::Depth, masked_depth_bundle, GeometryKind::StaticMesh}) == 0)) {
                return Err("material " + entry->instance->id().string() +
                           " must have a mask set and a masked depth pipeline exactly when it is masked");
            }
            if (entry->mask != nullptr) {
                mask_sets.insert(entry->mask.get());
            }
            const auto prepared =
                pipelines.find({colorPass(blend).pass, colorBundle(material), GeometryKind::StaticMesh});
            if (entry->set == nullptr || prepared == pipelines.end() || &prepared->second != entry->pipeline) {
                return Err("material " + entry->instance->id().string() +
                           " lacks a set sealed for the prepared pipeline of its blend's color pass");
            }
            material_sets.insert(entry->set.get());
        }
        std::unordered_set<const program::ProgramSealedBindingSet *> live_objects;
        for (const Sealed &set : object_sets) {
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
        for (const Draw &draw : passDraws(ScenePass::Shadow)) {
            if (draw.tile == nullptr || draw.tile < shadow_tiles.data() ||
                draw.tile >= shadow_tiles.data() + cascades.cascades.size()) {
                return Err("a shadow draw renders into no cascade of the last frame");
            }
        }
        // A draw missing a set would silently draw a placeholder (decision 1), so coverage is checked here.
        if (passDraws(ScenePass::Depth).size() != passDraws(ScenePass::Forward).size()) {
            return Err("every opaque and masked section must draw in both the depth and the forward pass");
        }
        const std::vector<Draw> &translucent = passDraws(ScenePass::Translucent);
        if (!std::is_sorted(translucent.begin(), translucent.end(), backToFront)) {
            return Err("translucent draws must be recorded back to front");
        }
        for (usize pass = 0; pass < scene_pass_count; ++pass) {
            const bool color = pass == index(ScenePass::Forward) || pass == index(ScenePass::Translucent);
            for (const Draw &draw : draws[pass]) {
                const bool material_live =
                    color ? material_sets.count(draw.material.get()) != 0
                          : (masked_pipelines.count(draw.pipeline) != 0 ? mask_sets.count(draw.material.get()) != 0
                                                                        : draw.material == nullptr);
                if (pass_pipelines[pass].count(draw.pipeline) == 0) {
                    return Err(std::string("a ") + pass_labels[pass] + " draw uses a pipeline of another pass");
                }
                if (geometry_sets.count(draw.geometry.get()) == 0 || live_objects.count(draw.object.get()) == 0 ||
                    !material_live) {
                    return Err("a recorded draw lacks a live geometry, object, material or mask set");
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

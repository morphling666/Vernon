#include "asset/asset_service.h"
#include "backends/OpenGL/opengl_impl.h"
#include "backends/backend.h"
#include "backends/device_buffer.h"
#include "backends/runtime.h"
#include "env.h"
#include "model/import/object_loader.h"
#include "model/mesh_build.h"
#include "probe_geometry_kind.h"
#include "program/core/program_graph.h"
#include "program/core/program_invocation.h"
#include "program/core/program_schedule.h"
#include "render/frame/debug_draw.h"
#include "render/frame/frame_graph.h"
#include "render/frame/frame_values.h"
#include "render/frame/geometry_kind_passes.h"
#include "render/frame/instance_table.h"
#include "render/frame/post_passes.h"
#include "render/frame/selection_outline.h"
#include "render/frame/sky_passes.h"
#include "render/material/asset/material_binding.h"
#include "render/readback.h"
#include "render/scene/mesh_geometry.h"
#include "render/scene/terrain_patch.h"
#include "render/texture/asset/texture_asset_provider.h"
#include "render/texture/texture.h"
#include "render/texture/texture_binding.h"
#include "render/texture/texture_storage.h"
#include "testing/common.h"
#include "testing/test_device.h"
#include "utils/typed_transform.hpp"

#include <SDL3/SDL_video.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <sstream>
#include <string_view>

namespace vernon::render {
namespace {

constexpr u32 extent = 32;
constexpr usize depth_node = 0;
constexpr usize forward_node = 1;
constexpr usize display_node = 2;

constexpr std::array<f32, 16> identity{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

/// Packs a Struct parameter in its reflected layout from leaf values given per field; f64 holds every u32 exactly.
std::vector<u8> packStruct(const program::ProgramParameter &parameter,
                           const std::map<std::string, std::vector<f64>> &fields) {
    std::vector<u8> bytes(parameter.value_layout.byte_size);
    for (const program::ProgramValueLeaf &leaf : parameter.value_layout.leaves) {
        EXPECT_EQ(leaf.path.size(), 1U) << parameter.name;
        const auto found = fields.find(leaf.path.front().field);
        EXPECT_NE(found, fields.end()) << parameter.name << "." << leaf.path.front().field;
        if (found == fields.end()) {
            continue;
        }
        EXPECT_EQ(found->second.size(), leaf.scalar_count) << parameter.name << "." << leaf.path.front().field;
        EXPECT_TRUE(leaf.dtype == VERNON_DATA_U32 || leaf.dtype == VERNON_DATA_F32);
        for (u32 index = 0; index < leaf.scalar_count; ++index) {
            u8 *target = bytes.data() + leaf.byte_offset + (index * 4);
            if (leaf.dtype == VERNON_DATA_U32) {
                const auto value = static_cast<u32>(found->second[index]);
                std::memcpy(target, &value, sizeof(value));
            } else {
                const auto value = static_cast<f32>(found->second[index]);
                std::memcpy(target, &value, sizeof(value));
            }
        }
    }
    return bytes;
}

constexpr const char *unframed_name = "tests.frame_graph:Unframed";
constexpr const char *stateless_name = "tests.frame_graph:Stateless";
constexpr const char *counted_name = "tests.frame_graph:Counted";

/// A kind registered without a frame half.
GeometryKindId unframedKind() {
    static const GeometryKindId kind =
        registerGeometryKind(std::make_unique<testing::ProbeKind>(unframed_name)).expect("the unframed name is free");
    return kind;
}

class StatelessPasses final : public GeometryKindPasses {
public:
    StatelessPasses() : GeometryKindPasses(stateless_name, false) {}

    std::unique_ptr<GeometryKindState> makeState() const override { return nullptr; }
};

/// A kind whose frame half makes no state.
GeometryKindId statelessKind() {
    static const GeometryKindId kind = [] {
        const GeometryKindId registered = registerGeometryKind(std::make_unique<testing::ProbeKind>(stateless_name))
                                              .expect("the stateless name is free");
        registerGeometryKindPasses(std::make_unique<StatelessPasses>()).expect("the stateless frame half is free");
        return registered;
    }();
    return kind;
}

/// What the frame half of the counted kind was asked, over the whole test program.
struct CountedCalls {
    u32 mirrors{};
    u32 removed_proxies{};
};

CountedCalls &countedCalls() {
    static CountedCalls calls;
    return calls;
}

class CountedMirror final : public GeometryRowMirror {
public:
    program::ProgramIndexedDraw draw(const GeometrySection &) const override { return {}; }

    Result<const SealedSet *, std::string> geometrySet(const RenderProxy &, GeometryPassContext &) override {
        return Err(std::string("counted rows draw nothing"));
    }

    Result<Unit, std::string> validate(LiveSets &) const override { return Ok(unit); }
};

class CountedState final : public GeometryKindState {
public:
    Result<std::unique_ptr<GeometryRowMirror>, std::string> mirror(const Geometry &, GeometryPassContext &) override {
        ++countedCalls().mirrors;
        return Ok<std::unique_ptr<GeometryRowMirror>>(std::make_unique<CountedMirror>());
    }

    void removeProxy(u32) override { ++countedCalls().removed_proxies; }
};

class CountedPasses final : public GeometryKindPasses {
public:
    CountedPasses() : GeometryKindPasses(counted_name, false) {}

    std::unique_ptr<GeometryKindState> makeState() const override { return std::make_unique<CountedState>(); }
};

/// A kind registered with a frame half that counts what it is asked and draws nothing.
GeometryKindId countedKind() {
    static const GeometryKindId kind = [] {
        const GeometryKindId registered =
            registerGeometryKind(std::make_unique<testing::ProbeKind>(counted_name)).expect("the counted name is free");
        registerGeometryKindPasses(std::make_unique<CountedPasses>()).expect("the counted frame half is free");
        return registered;
    }();
    return kind;
}

TEST(GeometryKindPassesTest, EveryBuiltInKindHasAFrameHalfAndEachNameIsTakenOnce) {
    for (const GeometryKindId kind : {staticMeshKind(), skinnedMeshKind(), deformedMeshKind(), terrainKind()}) {
        auto passes = geometryKindPasses(kind->name());
        ASSERT_TRUE(passes) << passes.unwrap_err();
        EXPECT_EQ(passes.unwrap()->name(), kind->name());
        EXPECT_EQ(passes.unwrap()->surfaceData(), kind == terrainKind()) << kind->name();
    }
    const GeometryKindId counted = countedKind();
    EXPECT_EQ(geometryKindPasses(counted->name()).unwrap()->name(), counted->name());
    EXPECT_FALSE(registerGeometryKindPasses(std::make_unique<CountedPasses>()));
    EXPECT_FALSE(registerGeometryKindPasses(nullptr));
    auto missing = geometryKindPasses(unframedKind()->name());
    ASSERT_FALSE(missing);
    EXPECT_NE(missing.unwrap_err().find(unframed_name), std::string::npos) << missing.unwrap_err();
}

class DeviceBufferTest : public AppTestEnvironment {};

TEST_F(DeviceBufferTest, RegionWritesReplaceOnlyTheirRegions) {
    std::vector<u32> values(16);
    std::iota(values.begin(), values.end(), 0U);
    auto created = backend::DeviceBuffer::upload(values.data(), values.size() * sizeof(u32));
    ASSERT_TRUE(created) << created.unwrap_err();
    const std::shared_ptr<backend::DeviceBuffer> buffer = std::move(created).unwrap();
    const std::array<u32, 2> head{100, 101};
    const std::array<u32, 3> tail{110, 111, 112};
    auto written = buffer->write(std::vector<VernonHalBufferWrite>{{1 * sizeof(u32), head.data(), sizeof(head)},
                                                                   {10 * sizeof(u32), tail.data(), sizeof(tail)}});
    ASSERT_TRUE(written) << written.unwrap_err();
    std::vector<u32> read(values.size());
    auto got = buffer->read(0, read.data(), read.size() * sizeof(u32));
    ASSERT_TRUE(got) << got.unwrap_err();
    std::vector<u32> expected = values;
    std::copy(head.begin(), head.end(), expected.begin() + 1);
    std::copy(tail.begin(), tail.end(), expected.begin() + 10);
    EXPECT_EQ(read, expected);
    EXPECT_TRUE(buffer->write(std::vector<VernonHalBufferWrite>{}));
    EXPECT_FALSE(buffer->write(std::vector<VernonHalBufferWrite>{{14 * sizeof(u32), tail.data(), sizeof(tail)}}));
}

/// The bound-attachment frame of `specs/render/frame_graph.md`: depth prepass, forward with depth EQUAL and the
/// display resolve as three unlinked nodes of one graph, sharing a depth and an HDR color image by binding.
class FrameGraphLinkTest : public AppTestEnvironment {
protected:
    struct Object {
        f32 scale{};
        f32 depth{};
        std::array<f32, 4> base_color{};
        u32 id{};
    };

    void SetUp() override {
        auto depth_asset = asset::AssetService::load<program::ProgramAsset>("programs/materials/depth");
        ASSERT_TRUE(depth_asset) << depth_asset.unwrap_err();
        depth_asset_ = std::move(depth_asset).unwrap();
        auto lit = asset::AssetService::load<material::Material>("materials/default_lit");
        ASSERT_TRUE(lit) << lit.unwrap_err();
        lit_ = std::move(lit).unwrap();
        auto forward_asset = asset::AssetService::load<program::ProgramAsset>(
            material::materialProgramId(material::MaterialContext::Forward, lit_->surface()));
        ASSERT_TRUE(forward_asset) << forward_asset.unwrap_err();
        forward_asset_ = std::move(forward_asset).unwrap();
        auto display_asset = asset::AssetService::load<program::ProgramAsset>("pipelines/display_resolve");
        ASSERT_TRUE(display_asset) << display_asset.unwrap_err();
        display_asset_ = std::move(display_asset).unwrap();

        auto depth_variant = material::materialProgramVariant(geometryIdentity(staticMeshKind()), nullptr);
        ASSERT_TRUE(depth_variant) << depth_variant.unwrap_err();
        depth_variant_ = std::move(depth_variant).unwrap();
        auto forward_variant = material::materialProgramVariant(geometryIdentity(staticMeshKind()), &lit_->surface());
        ASSERT_TRUE(forward_variant) << forward_variant.unwrap_err();
        forward_variant_ = std::move(forward_variant).unwrap();
        auto depth_program = depth_asset_->resolve(depth_variant_);
        ASSERT_TRUE(depth_program) << depth_program.unwrap_err();
        depth_program_ = std::move(depth_program).unwrap();
        auto forward_program = forward_asset_->resolve(forward_variant_);
        ASSERT_TRUE(forward_program) << forward_program.unwrap_err();
        forward_program_ = std::move(forward_program).unwrap();
        auto display_program = display_asset_->resolve();
        ASSERT_TRUE(display_program) << display_program.unwrap_err();
        display_program_ = std::move(display_program).unwrap();

        createMesh();
        createTexture(hdr_color_, TextureFormat::RGBA16Float, TextureUsage::ColorAttachment | TextureUsage::Sampled);
        createTexture(object_ids_, TextureFormat::R32UInt,
                      TextureUsage::ColorAttachment | TextureUsage::TransferSource);
        createTexture(object_motion_, TextureFormat::RG16Float,
                      TextureUsage::ColorAttachment | TextureUsage::TransferSource);
        createTexture(scene_depth_, TextureFormat::D32Float, TextureUsage::DepthStencilAttachment);
        createTexture(shadow_map_, TextureFormat::D32Float,
                      TextureUsage::DepthStencilAttachment | TextureUsage::Sampled);
        createTexture(display_, TextureFormat::RGBA8UNorm,
                      TextureUsage::ColorAttachment | TextureUsage::TransferSource);
        createSkyLight();
    }

    /// A black sky cube and zero irradiance coefficients: the forward pass's sky light adds nothing.
    void createSkyLight() {
        Texture2DDescriptor coefficients;
        coefficients.size = {9, 1};
        coefficients.format = TextureFormat::RGBA16Float;
        const std::array<u16, 9 * 4> zeros{};
        Texture2DUploadDescriptor upload;
        upload.size = coefficients.size;
        upload.data_type = TextureDataType::Float16;
        upload.data = zeros.data();
        ASSERT_TRUE(sky_irradiance_.createTexture(defaultResidentStorage(), coefficients, {&upload, 1}));
        TextureCubeMapDescriptor cube;
        cube.size = {1};
        const std::array<u8, 4> black{0, 0, 0, 255};
        std::array<TextureCubeUploadDescriptor, texture_cube_face_count> faces{};
        for (usize face = 0; face < faces.size(); ++face) {
            faces[face].array_layer = static_cast<u32>(face);
            faces[face].size = {1, 1};
            faces[face].data = black.data();
        }
        ASSERT_TRUE(sky_.createTexture(defaultResidentStorage(), cube, {faces.data(), faces.size()}));
    }

    void createMesh() {
        const auto stream = [](std::shared_ptr<backend::DeviceBuffer> &buffer, const auto &values, u32 usage) {
            auto uploaded = backend::DeviceBuffer::upload(values.data(), sizeof(values), usage);
            ASSERT_TRUE(uploaded) << uploaded.unwrap_err();
            buffer = std::move(uploaded).unwrap();
        };
        constexpr u32 vertex = VERNON_HAL_BUFFER_STORAGE | VERNON_HAL_BUFFER_VERTEX;
        stream(positions_, quad_positions, vertex);
        stream(normals_, quad_normals, vertex);
        stream(tangents_, quad_tangents, vertex);
        stream(uvs_, quad_uvs, vertex);
        stream(colors_, quad_colors, vertex);
        stream(indices_, quad_indices, VERNON_HAL_BUFFER_INDEX);
    }

    static void createTexture(Texture2D &texture, TextureFormat format, TextureUsage usage) {
        Texture2DDescriptor descriptor;
        descriptor.size = {extent, extent};
        descriptor.format = format;
        descriptor.usage = usage;
        ASSERT_TRUE(texture.createTexture(defaultResidentStorage(), descriptor, {}));
    }

    void bindGeometry(program::ProgramBindingSet &bindings, const std::string &prefix) const {
        const std::string name = prefix + "geometry.";
        EXPECT_TRUE(bindings.bind(name + "position", program::table(positions_, VERNON_DATA_F32, {4, 3})));
        EXPECT_TRUE(bindings.bind(name + "normal", program::table(normals_, VERNON_DATA_F32, {4, 3})));
        EXPECT_TRUE(bindings.bind(name + "tangent", program::table(tangents_, VERNON_DATA_F32, {4, 4})));
        EXPECT_TRUE(bindings.bind(name + "uv0", program::table(uvs_, VERNON_DATA_F32, {4, 2})));
        EXPECT_TRUE(bindings.bind(name + "color0", program::table(colors_, VERNON_DATA_F32, {4, 4})));
    }

    program::ProgramIndexedDraw quadDraw() const {
        return {{indices_->handle(), 0, indices_->byteSize(), static_cast<u32>(quad_indices.size()), indices_}};
    }

    /// Binds one instance: a row of the fixture's instance table, scaled in x and y and pushed back to the depth.
    void bindObject(program::ProgramBindingSet &bindings, const std::string &prefix, const Object &object) {
        const u32 row = instances_.allocate();
        // The same placement now and at the previous frame.
        std::array<f32, 40> floats{};
        for (usize previous : {0, 20}) {
            floats[previous + 2] = object.depth;
            floats[previous + 8] = object.scale;
            floats[previous + 13] = object.scale;
            floats[previous + 18] = 1.0F;
        }
        const std::array<u32, 2> uints{object.id, 0};
        instances_.write(row, floats.data(), uints.data());
        ASSERT_TRUE(instances_.flush());
        auto rows = backend::DeviceBuffer::upload(&row, sizeof(row), vertex_buffer_usage);
        ASSERT_TRUE(rows) << rows.unwrap_err();
        auto transforms = programImageBinding(instances_.floats());
        ASSERT_TRUE(transforms) << transforms.unwrap_err();
        auto ids = programImageBinding(instances_.uints());
        ASSERT_TRUE(ids) << ids.unwrap_err();
        EXPECT_TRUE(bindings.bind(prefix + "instances.row", program::table(rows.unwrap(), VERNON_DATA_U32, {1})));
        EXPECT_TRUE(bindings.bind(prefix + "instances.transforms", transforms.unwrap()));
        EXPECT_TRUE(bindings.bind(prefix + "instances.ids", ids.unwrap()));
    }

    /// No cascades, so surfaces are fully lit and never read the shadow map.
    void bindShadows(program::ProgramBindingSet &bindings, const program::ProgramExecutable &program,
                     const std::string &prefix) const {
        const std::vector<u8> none(program.findParameter("shadows")->value_layout.byte_size);
        EXPECT_TRUE(bindings.bindValue(prefix + "shadows", none.data(), none.size()));
        auto source = programImageBinding(shadow_map_);
        ASSERT_TRUE(source) << source.unwrap_err();
        EXPECT_TRUE(bindings.bind(prefix + "shadow_map", source.unwrap()));
    }

    void bindMaterial(program::ProgramBindingSet &bindings, const std::string &prefix, const Object &object) {
        nlohmann::json parameters = lit_->parameters();
        parameters["params"]["base_color"] = object.base_color;
        auto compiled = material::MaterialBindings::compile(*forward_program_, parameters);
        ASSERT_TRUE(compiled) << compiled.unwrap_err();
        for (const auto &value : compiled.unwrap().values()) {
            EXPECT_TRUE(bindings.bindValue(prefix + value.parameter, value.bytes.data(), value.bytes.size()));
        }
        for (const auto &image : compiled.unwrap().images()) {
            auto resolved = resources_.image(image.texture, image.dimension);
            ASSERT_TRUE(resolved) << resolved.unwrap_err();
            EXPECT_TRUE(bindings.bind(prefix + image.parameter, resolved.unwrap()));
        }
        for (const auto &sampler : compiled.unwrap().samplers()) {
            auto resolved = resources_.sampler(sampler.descriptor);
            ASSERT_TRUE(resolved) << resolved.unwrap_err();
            EXPECT_TRUE(bindings.bind(prefix + sampler.parameter, resolved.unwrap()));
        }
    }

    static void bindView(program::ProgramBindingSet &bindings, const program::ProgramExecutable &program,
                         const std::string &prefix) {
        const auto view = packStruct(*program.findParameter("view"),
                                     {{"view_projection", {identity.begin(), identity.end()}},
                                      {"camera_high", {0.0F, 0.0F, 0.0F, 0.0F}},
                                      {"camera_low", {0.0F, 0.0F, 0.0F, 0.0F}},
                                      {"time", {0.0F, 0.0F, 0.0F, 0.0F}},
                                      {"camera_wrapped", {0.0F, 0.0F, 0.0F, 0.0F}},
                                      {"previous_view_projection", {identity.begin(), identity.end()}},
                                      {"camera_motion", {0.0F, 0.0F, 0.0F, 0.0F}},
                                      {"texture_bias", {0.0F}}});
        EXPECT_TRUE(bindings.bindValue(prefix + "view", view.data(), view.size()));
    }

    static void bindLighting(program::ProgramBindingSet &bindings, const program::ProgramExecutable &program,
                             const std::string &prefix) {
        // Ambient only, so a surface's output is its base color.
        const auto lighting =
            packStruct(*program.findParameter("lighting"), {{"direction", {0.0F, 1.0F, 0.0F, 0.0F}},
                                                            {"radiance", {0.0F, 0.0F, 0.0F, 0.0F}},
                                                            {"ambient", {1.0F, 1.0F, 1.0F, 0.0F}},
                                                            {"environment", {0.0F, 0.0F, 0.0F, 0.0F}}});
        EXPECT_TRUE(bindings.bindValue(prefix + "lighting", lighting.data(), lighting.size()));
    }

    void bindSkyLight(program::ProgramBindingSet &bindings, const std::string &prefix) {
        auto irradiance = programImageBinding(sky_irradiance_);
        ASSERT_TRUE(irradiance) << irradiance.unwrap_err();
        EXPECT_TRUE(bindings.bind(prefix + "sky_irradiance", irradiance.unwrap()));
        auto environment = programImageBinding(sky_);
        ASSERT_TRUE(environment) << environment.unwrap_err();
        EXPECT_TRUE(bindings.bind(prefix + "environment", environment.unwrap()));
        auto sampler = resources_.sampler(SamplerDescriptor2D{});
        ASSERT_TRUE(sampler) << sampler.unwrap_err();
        EXPECT_TRUE(bindings.bind(prefix + "environment_sampler", sampler.unwrap()));
    }

    std::shared_ptr<const program::ProgramSealedBindingSet>
    seal(const program::ProgramBindingSet &bindings,
         const std::shared_ptr<const program::ProgramGraphicsPipeline> &pipeline) const {
        auto sealed = bindings.seal(pipeline);
        EXPECT_TRUE(sealed) << sealed.unwrap_err();
        return sealed ? std::move(sealed).unwrap() : nullptr;
    }

    static constexpr std::array<f32, 12> quad_positions{-1, -1, 0, 1, -1, 0, 1, 1, 0, -1, 1, 0};
    static constexpr std::array<f32, 12> quad_normals{0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1};
    static constexpr std::array<f32, 16> quad_tangents{1, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1};
    static constexpr std::array<f32, 8> quad_uvs{0, 0, 1, 0, 1, 1, 0, 1};
    static constexpr std::array<f32, 16> quad_colors{1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};
    static constexpr std::array<u32, 6> quad_indices{0, 1, 2, 0, 2, 3};

    asset::AssetHandle<program::ProgramAsset> depth_asset_;
    asset::AssetHandle<program::ProgramAsset> forward_asset_;
    asset::AssetHandle<program::ProgramAsset> display_asset_;
    asset::AssetHandle<material::Material> lit_;
    program::ProgramVariant depth_variant_;
    program::ProgramVariant forward_variant_;
    std::shared_ptr<program::ProgramExecutable> depth_program_;
    std::shared_ptr<program::ProgramExecutable> forward_program_;
    std::shared_ptr<program::ProgramExecutable> display_program_;
    material::AssetMaterialResourceResolver resources_{backend::Runtime::halDevice()};
    InstanceTable instances_{10, 2};
    std::shared_ptr<backend::DeviceBuffer> positions_;
    std::shared_ptr<backend::DeviceBuffer> normals_;
    std::shared_ptr<backend::DeviceBuffer> tangents_;
    std::shared_ptr<backend::DeviceBuffer> uvs_;
    std::shared_ptr<backend::DeviceBuffer> colors_;
    std::shared_ptr<backend::DeviceBuffer> indices_;
    Texture2D hdr_color_;
    Texture2D object_ids_;
    Texture2D object_motion_;
    Texture2D scene_depth_;
    Texture2D shadow_map_;
    Texture2D display_;
    Texture2D sky_irradiance_;
    TextureCubeMap sky_;
};

TEST_F(FrameGraphLinkTest, ForwardTestsEqualAgainstTheBoundPrepassDepth) {
    auto created = program::ProgramGraph::create(*depth_asset_);
    ASSERT_TRUE(created) << created.unwrap_err();
    program::ProgramGraph graph = std::move(created).unwrap();
    auto depth = graph.add(*depth_asset_, depth_variant_);
    ASSERT_TRUE(depth) << depth.unwrap_err();
    auto forward = graph.add(*forward_asset_, forward_variant_);
    ASSERT_TRUE(forward) << forward.unwrap_err();
    auto display = graph.add(*display_asset_);
    ASSERT_TRUE(display) << display.unwrap_err();
    const std::array<std::pair<program::ProgramNode, const program::ProgramExecutable *>, 3> nodes{
        {{depth.unwrap(), depth_program_.get()},
         {forward.unwrap(), forward_program_.get()},
         {display.unwrap(), display_program_.get()}}};
    const std::array<std::string, 3> prefixes{"depth.", "forward.", "display."};
    for (usize node = 0; node < nodes.size(); ++node) {
        for (const program::ProgramParameter &parameter : nodes[node].second->parameters()) {
            auto boundary = nodes[node].first.boundary(VERNON_PROGRAM_BOUNDARY_INPUT, parameter.name);
            ASSERT_TRUE(boundary) << boundary.unwrap_err();
            auto exported = graph.exportBoundary(boundary.unwrap(), prefixes[node] + parameter.name);
            ASSERT_TRUE(exported) << exported.unwrap_err();
        }
    }
    auto resolved = graph.resolve();
    ASSERT_TRUE(resolved) << resolved.unwrap_err();
    const std::shared_ptr<program::ProgramExecutable> frame = std::move(resolved).unwrap();
    ASSERT_EQ(frame->graphicsNodeCount(), 3U);

    auto depth_pipeline = program::ProgramGraphicsPipeline::create(frame, depth_node, depth_program_);
    ASSERT_TRUE(depth_pipeline) << depth_pipeline.unwrap_err();
    auto forward_pipeline = program::ProgramGraphicsPipeline::create(frame, forward_node, forward_program_);
    ASSERT_TRUE(forward_pipeline) << forward_pipeline.unwrap_err();

    // IDs above 2^24, which a float target could not hold exactly.
    const Object far{1.0F, 0.6F, {0.25F, 0.5F, 0.75F, 1.0F}, (1U << 24U) + 1U};
    const Object near{0.5F, 0.2F, {0.75F, 0.25F, 0.5F, 1.0F}, 0xFFFFFFFEU};

    // The invocation binds every exported parameter; for per-draw ones it is the initial binding a draw falls
    // back to when no set covers it.
    program::ProgramBindingSet bindings(frame);
    bindGeometry(bindings, prefixes[depth_node]);
    bindObject(bindings, prefixes[depth_node], far);
    bindView(bindings, *depth_program_, prefixes[depth_node]);
    bindGeometry(bindings, prefixes[forward_node]);
    bindObject(bindings, prefixes[forward_node], far);
    bindView(bindings, *forward_program_, prefixes[forward_node]);
    bindLighting(bindings, *forward_program_, prefixes[forward_node]);
    bindShadows(bindings, *forward_program_, prefixes[forward_node]);
    bindSkyLight(bindings, prefixes[forward_node]);
    bindMaterial(bindings, prefixes[forward_node], far);
    auto hdr_source = programImageBinding(hdr_color_);
    ASSERT_TRUE(hdr_source) << hdr_source.unwrap_err();
    ASSERT_TRUE(bindings.bind(prefixes[display_node] + "sceneColor", hdr_source.unwrap()));
    auto complete = bindings.validate();
    ASSERT_TRUE(complete) << complete.unwrap_err();

    const auto sets = [&](const std::shared_ptr<const program::ProgramGraphicsPipeline> &pipeline, bool with_material) {
        std::vector<std::shared_ptr<const program::ProgramSealedBindingSet>> geometry_and_objects;
        program::ProgramBindingSet geometry(pipeline->program());
        bindGeometry(geometry, "");
        geometry_and_objects.push_back(seal(geometry, pipeline));
        for (const Object &object : {far, near}) {
            program::ProgramBindingSet per_object(pipeline->program());
            bindObject(per_object, "", object);
            if (with_material) {
                bindMaterial(per_object, "", object);
            }
            geometry_and_objects.push_back(seal(per_object, pipeline));
        }
        return geometry_and_objects;
    };
    const auto depth_sets = sets(depth_pipeline.unwrap(), false);
    const auto forward_sets = sets(forward_pipeline.unwrap(), true);

    // Forward draws the far object first: where the near one covers it, the bound prepass depth fails its EQUAL test.
    const auto record = [&](const std::shared_ptr<const program::ProgramGraphicsPipeline> &pipeline,
                            const std::vector<std::shared_ptr<const program::ProgramSealedBindingSet>> &object_sets,
                            usize node) {
        program::ProgramGraphicsRecording commands;
        commands.bindPipeline(pipeline);
        commands.bindSet(object_sets[0]);
        for (usize object = 1; object < object_sets.size(); ++object) {
            commands.bindSet(object_sets[object]);
            commands.drawIndexed(quadDraw());
        }
        auto recording = program::ProgramRecording::create(bindings, node);
        EXPECT_TRUE(recording) << recording.unwrap_err();
        EXPECT_TRUE(recording.unwrap()->record(std::move(commands)));
        return recording.unwrap();
    };

    program::ProgramInvocation invocation(bindings);
    const auto view = [](const Texture2D &texture) {
        auto handle = texture.deviceViewHandle();
        EXPECT_TRUE(handle) << handle.unwrap_err();
        return handle ? handle.unwrap() : nullptr;
    };
    for (const usize node : {depth_node, forward_node}) {
        program::ProgramDepthTargetBinding depth_target;
        depth_target.view = view(scene_depth_);
        depth_target.extent = {extent, extent};
        depth_target.depth_load_operation = node == depth_node ? program::ProgramAttachmentLoadOperation::Clear
                                                               : program::ProgramAttachmentLoadOperation::Preserve;
        depth_target.retained_resource = std::make_shared<Texture2D>(scene_depth_);
        ASSERT_TRUE(invocation.depthTarget(std::move(depth_target), node));
    }
    program::ProgramColorTargetBinding hdr_target;
    hdr_target.view = view(hdr_color_);
    hdr_target.extent = {extent, extent};
    hdr_target.load_operation = program::ProgramAttachmentLoadOperation::Clear;
    hdr_target.clear_color = VernonClearColor{{0.0F, 0.0F, 0.0F, 0.0F}};
    hdr_target.retained_resource = std::make_shared<Texture2D>(hdr_color_);
    ASSERT_TRUE(invocation.target(std::move(hdr_target), forward_node));
    program::ProgramColorTargetBinding id_target;
    id_target.location = 1;
    id_target.view = view(object_ids_);
    id_target.extent = {extent, extent};
    id_target.load_operation = program::ProgramAttachmentLoadOperation::Clear;
    id_target.clear_color.u32[0] = 0;
    id_target.retained_resource = std::make_shared<Texture2D>(object_ids_);
    ASSERT_TRUE(invocation.target(std::move(id_target), forward_node));
    program::ProgramColorTargetBinding motion_target;
    motion_target.location = 2;
    motion_target.view = view(object_motion_);
    motion_target.extent = {extent, extent};
    motion_target.load_operation = program::ProgramAttachmentLoadOperation::Clear;
    motion_target.clear_color = VernonClearColor{{0.0F, 0.0F, 0.0F, 0.0F}};
    motion_target.retained_resource = std::make_shared<Texture2D>(object_motion_);
    ASSERT_TRUE(invocation.target(std::move(motion_target), forward_node));
    program::ProgramColorTargetBinding display_target;
    display_target.view = view(display_);
    display_target.extent = {extent, extent};
    display_target.retained_resource = std::make_shared<Texture2D>(display_);
    ASSERT_TRUE(invocation.target(std::move(display_target), display_node));
    const std::array<std::shared_ptr<program::ProgramRecording>, 2> recordings{
        record(depth_pipeline.unwrap(), depth_sets, depth_node),
        record(forward_pipeline.unwrap(), forward_sets, forward_node)};
    for (const auto &recording : recordings) {
        ASSERT_TRUE(invocation.bindRecording(recording));
    }
    ASSERT_TRUE(invocation.setVertexCount(3, display_node));
    auto schedule = program::ProgramSchedule::link(frame);
    ASSERT_TRUE(schedule) << schedule.unwrap_err();
    auto called = invocation.call(*schedule.unwrap());
    ASSERT_TRUE(called) << called.unwrap_err();
    auto waited = called.unwrap().wait();
    ASSERT_TRUE(waited) << waited.unwrap_err();

    for (const auto &recording : recordings) {
        EXPECT_EQ(recording->telemetry().render_scopes, 1U) << recording->graphicsNode();
        EXPECT_EQ(recording->telemetry().draws, 2U) << recording->graphicsNode();
    }

    auto captured = captureTexture(display_);
    ASSERT_TRUE(captured) << captured.unwrap_err();
    const Image pixels = std::move(captured).unwrap();
    const auto expectColor = [&](u32 row, u32 column, const Object &object) {
        const auto pixel = pixels.atU8<4>(row, column);
        EXPECT_NEAR(pixel[0], object.base_color[0] * 255.0F, 2) << row << "," << column;
        EXPECT_NEAR(pixel[1], object.base_color[1] * 255.0F, 2) << row << "," << column;
        EXPECT_NEAR(pixel[2], object.base_color[2] * 255.0F, 2) << row << "," << column;
    };
    expectColor(extent / 2, extent / 2, near);
    expectColor(2, 2, far);
    expectColor(extent - 3, extent - 3, far);

    auto ids = captureUIntTexels(object_ids_);
    ASSERT_TRUE(ids) << ids.unwrap_err();
    const auto id = [&](u32 row, u32 column) { return ids.unwrap()[(row * extent) + column]; };
    EXPECT_EQ(id(extent / 2, extent / 2), near.id);
    EXPECT_EQ(id(2, 2), far.id);
    EXPECT_EQ(id(extent - 3, extent - 3), far.id);
}

/// The mesh the mesh build makes of the one object of an OBJ file.
std::shared_ptr<const geometry::SurfaceMesh> loadObj(const std::string &path) {
    auto loaded = importObj(path);
    EXPECT_TRUE(loaded) << loaded.unwrap_err();
    if (!loaded || loaded.unwrap().nodes.front().renderers.size() != 1) {
        ADD_FAILURE() << path << " does not hold exactly one object";
        return std::make_shared<const geometry::SurfaceMesh>();
    }
    const ImportedScene &scene = loaded.unwrap();
    return geometryMesh(
        buildGeometry(scene.meshes[scene.nodes.front().renderers.front().mesh].mesh).expect("the object builds"));
}

GeometryDesc wholeMesh(std::shared_ptr<const geometry::SurfaceMesh> mesh) { return meshGeometry(std::move(mesh)); }

/// The faces of `first` in material slot 0 and those of `second` in slot 1, with their corner columns.
std::shared_ptr<const geometry::SurfaceMesh> combine(const geometry::SurfaceMesh &first,
                                                     const geometry::SurfaceMesh &second) {
    namespace attributes = geometry::attributes;
    std::vector<Eigen::Vector3f> positions;
    std::vector<u32> face_sizes;
    std::vector<geometry::PointIndex> corner_points;
    std::vector<Eigen::Vector3f> normals;
    std::vector<Eigen::Vector4f> tangents;
    std::vector<Eigen::Vector2f> uvs;
    std::vector<u32> slots;
    for (const auto &[mesh, slot] : {std::pair{&first, 0U}, std::pair{&second, 1U}}) {
        const auto offset = static_cast<u32>(positions.size());
        positions.insert(positions.end(), mesh->positions().begin(), mesh->positions().end());
        const std::vector<Eigen::Vector3f> &normal = mesh->attributes().get(attributes::normal)->get();
        const std::vector<Eigen::Vector4f> &tangent = mesh->attributes().get(attributes::tangent)->get();
        const std::vector<Eigen::Vector2f> &uv = mesh->attributes().get(attributes::uv0)->get();
        for (const geometry::FaceIndex face : mesh->faces()) {
            face_sizes.push_back(mesh->faceSize(face));
            slots.push_back(slot);
            for (const geometry::CornerIndex corner : mesh->faceCorners(face)) {
                corner_points.emplace_back(offset + mesh->cornerPoint(corner).value);
                normals.push_back(normal[corner.value]);
                tangents.push_back(tangent[corner.value]);
                uvs.push_back(uv[corner.value]);
            }
        }
    }
    geometry::SurfaceMesh mesh =
        geometry::SurfaceMesh::fromPolygons(std::move(positions), face_sizes, corner_points).expect("two meshes");
    geometry::MeshAttributes &columns = mesh.attributes();
    columns.writable(attributes::normal).unwrap().get() = std::move(normals);
    columns.writable(attributes::tangent).unwrap().get() = std::move(tangents);
    columns.writable(attributes::uv0).unwrap().get() = std::move(uvs);
    columns.writable(attributes::material_slot).unwrap().get() = std::move(slots);
    return std::make_shared<const geometry::SurfaceMesh>(std::move(mesh));
}

/// The FrameGraph over the builtin floor and sphere models. Lighting is ambient only unless a test says otherwise,
/// so a DefaultLit surface shows its base color and an Unlit one its color in the HDR color the post passes read.
class FrameGraphTest : public AppTestEnvironment {
protected:
    using Color = Eigen::Vector3f;

    static constexpr u32 size = 64;
    static constexpr std::array<f32, 4> floor_color{0.25F, 0.5F, 0.75F, 1.0F};
    static constexpr std::array<f32, 4> sphere_color{0.75F, 0.25F, 0.5F, 1.0F};

    void SetUp() override {
        const std::string models = vernon_base_dir + "assets/builtin/models/obj/";
        floor_mesh_ = loadObj(models + "floor/floor.obj");
        sphere_mesh_ = loadObj(models + "sphere/sphere.obj");
        auto floor = geometry_.add(wholeMesh(floor_mesh_));
        ASSERT_TRUE(floor) << floor.unwrap_err();
        floor_ = floor.unwrap();
        auto sphere = geometry_.add(wholeMesh(sphere_mesh_));
        ASSERT_TRUE(sphere) << sphere.unwrap_err();
        sphere_ = sphere.unwrap();
        lit_ = addInstance("materials/default_lit", {{"params", {{"base_color", floor_color}}}});
        unlit_ = addInstance("materials/unlit", {{"params", {{"color", sphere_color}}}});

        Texture2DDescriptor descriptor;
        descriptor.size = {size, size};
        descriptor.format = TextureFormat::RGBA8UNorm;
        descriptor.usage = TextureUsage::ColorAttachment | TextureUsage::TransferSource;
        ASSERT_TRUE(display_.createTexture(defaultResidentStorage(), descriptor, {}));
    }

    void TearDown() override {
        // The frame holds the textures of the assets in `scratch_`, so it goes first.
        frame_.reset();
        if (!scratch_.empty()) {
            std::filesystem::remove_all(scratch_);
        }
    }

    MaterialInstanceHandle addInstance(const std::string &parent, const nlohmann::json &overrides) {
        auto loaded = asset::AssetService::load<material::MaterialInstance>(parent);
        EXPECT_TRUE(loaded) << loaded.unwrap_err();
        auto derived = material::MaterialInstance::derive(asset::AssetId("tests/" + std::to_string(++instances_)),
                                                          *loaded.unwrap(), overrides);
        EXPECT_TRUE(derived) << derived.unwrap_err();
        auto added = materials_.add(std::make_shared<const material::MaterialInstance>(std::move(derived).unwrap()));
        EXPECT_TRUE(added) << added.unwrap_err();
        return added.unwrap();
    }

    /// The floor model lies in the xz plane facing +y; turned to face the camera, which looks down -z.
    RenderProxyHandle addFloor(const Eigen::Vector3d &position, MaterialInstanceHandle material) {
        ProxyTransform transform;
        transform.translation = position;
        transform.rotation = Eigen::AngleAxisf(utils::radians(90.0F), Eigen::Vector3f::UnitX());
        return addProxy(floor_, {material}, transform);
    }

    /// The sphere scaled to unit radius.
    RenderProxyHandle addSphere(const Eigen::Vector3d &position, MaterialInstanceHandle material) {
        const geometry::AxisAlignedBound3f &bounds = geometry_.find(sphere_).unwrap().get().value.bounds;
        ProxyTransform transform;
        transform.translation = position - (bounds.center().cast<f64>() / (0.5 * bounds.sizes().maxCoeff()));
        transform.scale = Eigen::Vector3f::Constant(2.0F / bounds.sizes().maxCoeff());
        return addProxy(sphere_, {material}, transform);
    }

    /// A wall `distance` meters down -z from `camera` that covers a 60 degree view.
    RenderProxyHandle addWall(const Eigen::Vector3d &camera, f64 distance, MaterialInstanceHandle material) {
        const geometry::AxisAlignedBound3f &bounds = geometry_.find(floor_).unwrap().get().value.bounds;
        ProxyTransform transform;
        transform.translation = camera - Eigen::Vector3d(0.0, 0.0, distance);
        transform.rotation = Eigen::AngleAxisf(utils::radians(90.0F), Eigen::Vector3f::UnitX());
        transform.scale = Eigen::Vector3f::Constant(static_cast<f32>(2.0 * distance) / bounds.sizes().maxCoeff());
        return addProxy(floor_, {material}, transform);
    }

    MaterialInstanceHandle unlitColor(const std::array<f32, 4> &color) {
        return addInstance("materials/unlit", {{"params", {{"color", color}}}});
    }

    RenderProxyHandle addProxy(GeometryHandle geometry, std::vector<MaterialInstanceHandle> materials,
                               const ProxyTransform &transform) {
        RenderProxyDesc desc;
        desc.geometry = geometry;
        desc.section_materials = std::move(materials);
        desc.local_bounds = geometry_.find(geometry).unwrap().get().value.bounds;
        desc.transform = transform;
        auto added = scene_.add(desc);
        EXPECT_TRUE(added) << added.unwrap_err();
        return added.unwrap();
    }

    void compile(Option<FrameTier> tier = none, Antialiasing antialiasing = Antialiasing::None) {
        FrameSettings settings{{size, size}};
        settings.tier = tier;
        settings.antialiasing = antialiasing;
        auto compiled = FrameGraph::compile(settings, scene_, geometry_, materials_);
        ASSERT_TRUE(compiled) << compiled.unwrap_err();
        frame_ = std::move(compiled).unwrap();
    }

    /// Looks from `camera` down -z.
    static FrameView cameraView(const Eigen::Vector3d &camera = Eigen::Vector3d::Zero()) {
        FrameView view;
        view.position = camera;
        view.projection = render::perspective(utils::radians(60.0F), 1.0F, 0.1F, 100.0F);
        return view;
    }

    /// Renders, waits for the frame and checks every structure's invariants.
    void renderAndFinish(const FrameView &view, const FrameLighting &lighting, const FramePost &post) {
        auto rendered = frame_->render(view, lighting, post, display_);
        EXPECT_TRUE(rendered) << rendered.unwrap_err();
        auto finished = frame_->finish();
        EXPECT_TRUE(finished) << finished.unwrap_err();
        for (auto valid : {frame_->validate(), scene_.validate(), geometry_.validate(), materials_.validate()}) {
            EXPECT_TRUE(valid) << valid.unwrap_err();
        }
    }

    /// Renders and returns the HDR color, RGBA32F with row 0 at the top.
    Image renderHdr(const FrameView &view, const FrameLighting &lighting, const FramePost &post = {}) {
        renderAndFinish(view, lighting, post);
        auto captured = captureFloatTexels(frame_->hdrColor());
        EXPECT_TRUE(captured) << captured.unwrap_err();
        return captured ? std::move(captured).unwrap() : Image::createF32(size, size, 4);
    }

    /// Renders from `camera` and returns the HDR color.
    Image render(const Eigen::Vector3d &camera = Eigen::Vector3d::Zero(), const FrameLighting &lighting = ambient()) {
        return renderHdr(cameraView(camera), lighting);
    }

    /// Renders and returns the displayed image, RGBA8.
    Image renderDisplay(const FrameView &view, const FrameLighting &lighting, const FramePost &post) {
        renderAndFinish(view, lighting, post);
        auto captured = captureTexture(display_);
        EXPECT_TRUE(captured) << captured.unwrap_err();
        return captured ? std::move(captured).unwrap() : Image::createU8(size, size, 4);
    }

    static FrameLighting ambient() {
        FrameLighting lighting;
        lighting.ambient = Eigen::Vector3f::Ones();
        return lighting;
    }

    /// The object motion of the last rendered frame, RG32F with row 0 at the top.
    Image objectMotion() const {
        auto captured = captureFloatTexels(frame_->objectMotion());
        EXPECT_TRUE(captured) << captured.unwrap_err();
        return captured ? std::move(captured).unwrap() : Image::createF32(size, size, 2);
    }

    /// The object IDs of the last rendered frame, indexed like the captured display.
    std::vector<u32> objectIds() const {
        auto ids = captureUIntTexels(frame_->objectIds());
        EXPECT_TRUE(ids) << ids.unwrap_err();
        return ids ? std::move(ids).unwrap() : std::vector<u32>(static_cast<usize>(size) * size);
    }

    static u32 idAt(const std::vector<u32> &ids, u32 row, u32 column) { return ids[(row * size) + column]; }

    static Color texel(const Image &hdr, int row, int column) {
        const auto value = hdr.atF32<4>(static_cast<u32>(row), static_cast<u32>(column));
        return {value[0], value[1], value[2]};
    }

    static void expectColor(const Image &hdr, int row, int column, const std::array<f32, 4> &color) {
        ASSERT_TRUE(row >= 0 && static_cast<u32>(row) < hdr.height() && column >= 0 &&
                    static_cast<u32>(column) < hdr.width())
            << row << "," << column;
        const Color actual = texel(hdr, row, column);
        for (Eigen::Index channel = 0; channel < 3; ++channel) {
            EXPECT_NEAR(actual[channel], color[channel], 2.0F / 255.0F) << row << "," << column << " " << channel;
        }
    }

    MaterialInstanceHandle addTranslucent(const std::array<f32, 4> &color) {
        return addInstance("materials/unlit_translucent", {{"params", {{"color", color}}}});
    }

    /// An unlit `sphere_color` instance masked by a two-texel mask sampled nearest: red is 0 for u < 0.5, so the left
    /// half of a floor quad is cut. Its ids are unique to this test, since every test mounts its own copy.
    Result<MaterialInstanceHandle, std::string> addHalfMasked() {
        const std::string suffix = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
        const std::filesystem::path textures = scratch() / "textures";
        const std::filesystem::path materials = scratch() / "materials";
        std::filesystem::create_directories(textures);
        std::filesystem::create_directories(materials);
        Image mask = Image::createU8(2, 1, std::array<u8, 4>{0, 0, 0, 255});
        mask.setU8<4>(0, 1, {255, 0, 0, 255});
        if (!writePng(textures / "half.png", mask)) {
            return Err("cannot write the mask image");
        }
        const std::string texture_id = "tests/textures/half_mask_" + suffix;
        const std::string material_id = "tests/materials/half_masked_" + suffix;
        const nlohmann::json nearest = {{"address_u", "repeat"},
                                        {"address_v", "repeat"},
                                        {"min_filter", "nearest"},
                                        {"mag_filter", "nearest"},
                                        {"mipmap_mode", "nearest"}};
        std::ofstream(textures / "half.texture.json") << nlohmann::json{
            {"schema_version", texture_manifest_version},
            {"type", "texture"},
            {"id", texture_id},
            {"dimension", "2d"},
            {"usage", "linear"},
            {"source", "half.png"},
            {"streaming", "resident"},
            {"mips", {{"generate", false}}},
            {"sampler", nearest}}.dump(2);
        auto unlit = asset::AssetService::load<material::Material>("materials/unlit");
        if (!unlit) {
            return Err(std::move(unlit).unwrap_err());
        }
        nlohmann::json parameters = unlit.unwrap()->parameters();
        parameters["params"]["color"] = sphere_color;
        std::ofstream(materials / "half.material.json") << nlohmann::json{
            {"schema_version", 1},
            {"type", "material"},
            {"id", material_id},
            {"domain", "surface"},
            {"blend", "masked"},
            {"surface", unlit.unwrap()->surface()},
            {"opacity_mask", {{"texture", texture_id}, {"channel", "r"}, {"cutoff", 0.5}}},
            {"parameters", parameters}}.dump(2);
        auto cooked = cookAndMount(textures);
        if (!cooked) {
            return Err(std::move(cooked).unwrap_err());
        }
        auto mounted = asset::AssetService::mount(materials);
        if (!mounted) {
            return Err(std::move(mounted).unwrap_err());
        }
        return Ok(addInstance(material_id, nlohmann::json::object()));
    }

    /// Cooks the texture manifests under `textures` into this test's scratch directory and mounts them.
    Result<Unit, std::string> cookAndMount(const std::filesystem::path &textures) {
        auto cooked = cookTextureAssets(textures, scratch() / "cooked");
        if (!cooked) {
            return Err(std::move(cooked).unwrap_err());
        }
        auto mounted = asset::AssetService::mount(scratch() / "cooked");
        if (!mounted) {
            return Err(std::move(mounted).unwrap_err());
        }
        return Ok(unit);
    }

    /// A directory unique to this test, removed at teardown.
    const std::filesystem::path &scratch() {
        if (scratch_.empty()) {
            const auto suffix = std::chrono::steady_clock::now().time_since_epoch().count();
            scratch_ = std::filesystem::temp_directory_path() / ("vernon_frame_graph_" + std::to_string(suffix));
            std::filesystem::create_directories(scratch_);
        }
        return scratch_;
    }

    /// Imports `image` as a transient texture and returns the id materials reference it by.
    Result<std::string, std::string> importTexture(const std::string &name, const Image &image,
                                                   TextureContent content) {
        const std::filesystem::path path = scratch() / (name + ".png");
        if (!writePng(path, image)) {
            return Err("cannot write " + path.string());
        }
        auto provider = asset::AssetService::provider<Texture2DProvider>();
        if (!provider) {
            return Err(std::move(provider).unwrap_err());
        }
        auto imported = provider.unwrap().get().import(path, {}, {content, false, false});
        if (!imported) {
            return Err(std::move(imported).unwrap_err());
        }
        return Ok(imported.unwrap().id().string());
    }

    /// `source` composited over `destination` by the translucent blend.
    static std::array<f32, 4> over(const std::array<f32, 4> &source, const std::array<f32, 4> &destination) {
        std::array<f32, 4> result{0.0F, 0.0F, 0.0F, 1.0F};
        for (usize channel = 0; channel < 3; ++channel) {
            result[channel] = (source[channel] * source[3]) + (destination[channel] * (1.0F - source[3]));
        }
        return result;
    }

    /// The largest difference of any channel of any pixel, in the images' own units.
    static f64 maxDifference(const Image &left, const Image &right) {
        EXPECT_EQ(left.width(), right.width());
        EXPECT_EQ(left.height(), right.height());
        EXPECT_EQ(left.channels(), right.channels());
        EXPECT_EQ(left.type(), right.type());
        if (left.width() != right.width() || left.height() != right.height() || left.channels() != right.channels() ||
            left.type() != right.type()) {
            return 1.0e30;
        }
        f64 maximum = 0.0;
        if (left.type() == ImagePixelType::UInt8) {
            for (usize i = 0; i < left.valueCount(); ++i) {
                maximum = std::max(maximum,
                                   std::abs(static_cast<f64>(left.dataU8()[i]) - static_cast<f64>(right.dataU8()[i])));
            }
        } else {
            for (usize i = 0; i < left.valueCount(); ++i) {
                maximum = std::max(
                    maximum, std::abs(static_cast<f64>(left.dataF32()[i]) - static_cast<f64>(right.dataF32()[i])));
            }
        }
        return maximum;
    }

    static f64 maxAbs(const Image &image) {
        f64 maximum = 0.0;
        if (image.type() == ImagePixelType::UInt8) {
            for (usize i = 0; i < image.valueCount(); ++i) {
                maximum = std::max(maximum, static_cast<f64>(image.dataU8()[i]));
            }
        } else {
            for (usize i = 0; i < image.valueCount(); ++i) {
                maximum = std::max(maximum, std::abs(static_cast<f64>(image.dataF32()[i])));
            }
        }
        return maximum;
    }

    /// Mutations after the first frame must only rebuild mirrors: every pipeline stays.
    void expectStableStructure(u64 pipeline_builds) const {
        EXPECT_EQ(frame_->telemetry().scene.pipeline_builds, pipeline_builds);
    }

    /// The last rendered frame's counts of a graphics pass.
    program::ProgramGraphicsTelemetry passTelemetry(std::string_view label) const {
        const Option<FramePassTelemetry> found = frame_->telemetry().graph.pass(label);
        EXPECT_TRUE(found) << label;
        return found ? found->counts : program::ProgramGraphicsTelemetry{};
    }

    /// `before`, PostPasses' spans, then `after`. Each bloom pass draws alone, and exposure runs between the
    /// downsamples and the upsamples.
    static std::vector<std::vector<std::string>> aroundPost(std::vector<std::vector<std::string>> before,
                                                            const std::vector<std::vector<std::string>> &after) {
        for (usize level = 0; level < PostPasses::bloom_levels; ++level) {
            before.push_back({"bloom_down" + std::to_string(level)});
        }
        before.push_back({"exposure"});
        for (usize level = PostPasses::bloom_levels - 1; level-- > 0;) {
            before.push_back({"bloom_up" + std::to_string(level)});
        }
        before.insert(before.end(), after.begin(), after.end());
        return before;
    }

    /// `spans` after the instance cull, which the high tier runs before every other pass.
    std::vector<std::vector<std::string>> afterCull(std::vector<std::vector<std::string>> spans) const {
        if (frame_->tier() == FrameTier::High) {
            spans.insert(spans.begin(), {"instance_cull"});
        }
        return spans;
    }

    /// The spans cover exactly `expected`, in execution order, from the first pass's begin.
    static void expectSpans(const FrameTimings &timings, const std::vector<std::vector<std::string>> &expected) {
        std::string actual;
        for (const FramePassTiming &timing : timings.spans) {
            actual += " {";
            for (const std::string &pass : timing.passes) {
                actual += " " + pass;
            }
            actual += " }";
        }
        ASSERT_EQ(timings.spans.size(), expected.size()) << actual;
        EXPECT_EQ(timings.spans.front().begin_nanoseconds, 0U);
        for (usize span = 0; span < expected.size(); ++span) {
            const FramePassTiming &timing = timings.spans[span];
            EXPECT_EQ(timing.passes, expected[span]) << span;
            EXPECT_LE(timing.begin_nanoseconds, timing.end_nanoseconds) << span;
            if (span != 0) {
                EXPECT_LE(timings.spans[span - 1].begin_nanoseconds, timing.begin_nanoseconds) << span;
            }
        }
    }

    RenderScene scene_;
    GeometryTable geometry_;
    MaterialInstanceTable materials_;
    std::shared_ptr<const geometry::SurfaceMesh> floor_mesh_;
    std::shared_ptr<const geometry::SurfaceMesh> sphere_mesh_;
    GeometryHandle floor_;
    GeometryHandle sphere_;
    MaterialInstanceHandle lit_;
    MaterialInstanceHandle unlit_;
    u32 instances_{};
    Texture2D display_;
    std::unique_ptr<FrameGraph> frame_;
    // Empty until `scratch` creates it.
    std::filesystem::path scratch_;
};

TEST_F(FrameGraphTest, DrawsBuiltinModelsWithEachSurface) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    addSphere({0.0, 0.0, -5.0}, unlit_);
    compile();
    const Image pixels = render();
    expectColor(pixels, size / 2, size / 2, sphere_color);
    expectColor(pixels, 2, 2, floor_color);
    expectColor(pixels, size - 3, size - 3, floor_color);

    const FrameTelemetry telemetry = frame_->telemetry();
    for (const program::ProgramGraphicsTelemetry &pass : {passTelemetry("depth"), passTelemetry("forward")}) {
        EXPECT_EQ(pass.render_scopes, 1U);
        EXPECT_EQ(pass.draws, 2U);
    }
    // Each surface draws depth and shadows with its own Programs, which run its vertex().
    EXPECT_EQ(passTelemetry("depth").pipeline_binds, 2U);
    EXPECT_EQ(passTelemetry("forward").pipeline_binds, 2U);
    // Both proxies cast into at least one cascade, each cascade's draws binding the pipelines of the surfaces it sees.
    EXPECT_EQ(passTelemetry("shadow").render_scopes, 1U);
    EXPECT_GE(passTelemetry("shadow").draws, 2U);
    EXPECT_GE(passTelemetry("shadow").pipeline_binds, 2U);
    EXPECT_LE(passTelemetry("shadow").pipeline_binds, 2U * max_shadow_cascades);
    // At link: the passes' own shadow and depth, the lit forward and the unlit translucent placeholders' pipelines,
    // then each material's forward, depth and shadow, of which the lit forward is the placeholder's.
    EXPECT_EQ(telemetry.scene.pipeline_builds, 9U);
    EXPECT_EQ(telemetry.scene.geometry_uploads, 2U);
    EXPECT_EQ(telemetry.scene.material_set_builds, 2U);
    EXPECT_EQ(telemetry.scene.instance_writes, 2U);
}

TEST_F(FrameGraphTest, TelemetryTimesTheFrameEachRenderWaitedOn) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    compile();
    constexpr u64 frames = 4;
    for (u64 frame = 0; frame < frames; ++frame) {
        auto rendered = frame_->render(cameraView(), ambient(), {}, display_);
        ASSERT_TRUE(rendered) << rendered.unwrap_err();
        const Option<FrameTimings> timings = frame_->telemetry().graph.timings;
        if (frame < FrameGraph::frames_in_flight) {
            EXPECT_FALSE(timings) << frame;
        } else {
            ASSERT_TRUE(timings) << frame;
            EXPECT_EQ(timings->frame, frame - FrameGraph::frames_in_flight);
        }
    }
    auto finished = frame_->finish();
    ASSERT_TRUE(finished) << finished.unwrap_err();

    const Option<FrameTimings> timings = frame_->telemetry().graph.timings;
    ASSERT_TRUE(timings);
    EXPECT_EQ(timings->frame, frames - 1);
    const std::vector<std::vector<std::string>> spans =
        afterCull(aroundPost({{"shadow"}, {"depth"}, {"forward"}, {"translucent"}}, {{"display"}}));
    expectSpans(*timings, spans);
    EXPECT_EQ(timings->find("exposure"), &timings->spans[spans.size() - 1 - PostPasses::bloom_levels]);
    EXPECT_EQ(timings->find("sky"), nullptr);
}

// A device object the destroyed frame graph leaked keeps Runtime::shutdown from destroying the HAL device, which
// aborts the test process at exit.
TEST_F(FrameGraphTest, DestroyingAFrameGraphWithFramesInFlightReleasesEverything) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    compile();
    for (usize frame = 0; frame < FrameGraph::frames_in_flight; ++frame) {
        auto rendered = frame_->render(cameraView(), ambient(), {}, display_);
        ASSERT_TRUE(rendered) << rendered.unwrap_err();
    }
    frame_.reset();
}

/// The floor at z = -20 lit from +x+z, so a caster's shadow lands 1 unit toward -x per unit it stands in front of the
/// floor; ambient alone leaves half the base color.
class FrameGraphShadowTest : public FrameGraphTest {
protected:
    static constexpr std::array<f32, 4> shadowed{floor_color[0] * 0.5F, floor_color[1] * 0.5F, floor_color[2] * 0.5F,
                                                 1.0F};
    // The floor point at x = -3 seen from the origin.
    static constexpr int shadow_column = 24;
    static constexpr int lit_column = size - shadow_column;

    static FrameLighting sunlight() {
        FrameLighting lighting;
        lighting.direction = Eigen::Vector3f(1.0F, 0.0F, 1.0F).normalized();
        lighting.radiance = Eigen::Vector3f::Ones();
        lighting.ambient = Eigen::Vector3f::Constant(0.5F);
        return lighting;
    }

    static void expectLit(const Image &hdr, int row, int column) {
        ASSERT_FALSE(hdr.empty());
        EXPECT_GT(texel(hdr, row, column).z(), shadowed[2] + (20.0F / 255.0F)) << row << "," << column;
    }
};

TEST_F(FrameGraphShadowTest, CasterDarkensTheDirectLightOnReceivers) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    addSphere({0.0, 0.0, -17.0}, unlit_);
    compile();
    const Image pixels = render(Eigen::Vector3d::Zero(), sunlight());
    expectColor(pixels, size / 2, shadow_column, shadowed);
    expectLit(pixels, size / 2, lit_column);
    expectLit(pixels, 4, shadow_column);
    expectLit(pixels, size - 5, shadow_column);
}

TEST_F(FrameGraphShadowTest, ProxyFlagsAndTheShadowDistanceSwitchShadowsOff) {
    const RenderProxyHandle floor = addFloor({0.0, 0.0, -20.0}, lit_);
    const RenderProxyHandle sphere = addSphere({0.0, 0.0, -17.0}, unlit_);
    compile();
    expectColor(render(Eigen::Vector3d::Zero(), sunlight()), size / 2, shadow_column, shadowed);

    ASSERT_TRUE(scene_.setFlags(floor, ProxyFlags::Visible | ProxyFlags::CastShadow));
    expectLit(render(Eigen::Vector3d::Zero(), sunlight()), size / 2, shadow_column);
    ASSERT_TRUE(scene_.setFlags(floor, ProxyFlags::Visible | ProxyFlags::ReceiveShadow));

    ASSERT_TRUE(scene_.setFlags(sphere, ProxyFlags::Visible | ProxyFlags::ReceiveShadow));
    expectLit(render(Eigen::Vector3d::Zero(), sunlight()), size / 2, shadow_column);
    EXPECT_EQ(passTelemetry("shadow").draws, 0U);
    ASSERT_TRUE(scene_.setFlags(sphere, ProxyFlags::Visible | ProxyFlags::CastShadow));

    // The floor lies 20 units away, past a 10 unit shadow distance.
    FrameLighting near_only = sunlight();
    near_only.shadows.distance = 10.0F;
    expectLit(render(Eigen::Vector3d::Zero(), near_only), size / 2, shadow_column);
    expectColor(render(Eigen::Vector3d::Zero(), sunlight()), size / 2, shadow_column, shadowed);
}

TEST_F(FrameGraphShadowTest, BlendedSectionsCastNoShadow) {
    const RenderProxyHandle floor = addFloor({0.0, 0.0, -20.0}, lit_);
    ASSERT_TRUE(scene_.setFlags(floor, ProxyFlags::Visible | ProxyFlags::ReceiveShadow));
    addSphere({0.0, 0.0, -17.0}, addTranslucent({1.0F, 1.0F, 1.0F, 0.5F}));
    compile();
    expectLit(render(Eigen::Vector3d::Zero(), sunlight()), size / 2, shadow_column);
    EXPECT_EQ(passTelemetry("shadow").draws, 0U);
    EXPECT_EQ(passTelemetry("translucent").draws, 1U);
}

TEST_F(FrameGraphShadowTest, MaskedCastersShadowOnlyWithWhatTheyKeep) {
    auto masked = addHalfMasked();
    ASSERT_TRUE(masked) << masked.unwrap_err();
    addFloor({0.0, 0.0, -20.0}, lit_);
    addFloor({0.0, 0.0, -17.0}, masked.unwrap());
    compile();
    // Both columns see the floor through the hole. The light reaching x = -1.5 on it crosses the kept half at
    // x = +1.5; the light reaching x = -7 crosses the hole at x = -4.
    const Image pixels = render(Eigen::Vector3d::Zero(), sunlight());
    expectColor(pixels, size / 2, 28, shadowed);
    expectLit(pixels, size / 2, 12);
}

TEST_F(FrameGraphShadowTest, CastersOutsideTheViewShadowWhatItSees) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    // Outside the view, and 15 units toward the light from the floor, so its shadow falls on the view's center.
    addSphere({15.0, 0.0, -5.0}, unlit_);
    compile();
    const Image pixels = render(Eigen::Vector3d::Zero(), sunlight());
    EXPECT_GE(frame_->telemetry().scene.view_culled_proxies, 1U);
    EXPECT_EQ(passTelemetry("forward").draws, 1U);
    expectColor(pixels, size / 2, size / 2, shadowed);
    expectLit(pixels, size / 2, lit_column);
}

TEST_F(FrameGraphShadowTest, InstancesCullOneByOneAndThoseOutsideTheViewStillShadowIt) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    const RenderProxyHandle spheres = addSphere({0.0, 0.0, -17.0}, unlit_);
    ASSERT_TRUE(scene_.setFlags(spheres, scene_.find(spheres).unwrap().get().flags | ProxyFlags::Selectable));
    const f64 scale = scene_.find(spheres).unwrap().get().transform.scale.x();
    const auto shifted = [&](const Eigen::Vector3d &offset) {
        ProxyTransform instance;
        instance.translation = offset / scale;
        return instance;
    };
    // The second is outside the view, and its shadow falls on the floor at x = +3; the third is far from both.
    ASSERT_TRUE(scene_.setInstances(
        spheres, {shifted(Eigen::Vector3d::Zero()), shifted({18.0, 0.0, 12.0}), shifted({-60.0, 0.0, 0.0})}));
    compile();
    Image pixels = render(Eigen::Vector3d::Zero(), sunlight());
    const u64 culled = frame_->telemetry().scene.view_culled_instances;
    pixels = render(Eigen::Vector3d::Zero(), sunlight());
    EXPECT_EQ(frame_->telemetry().scene.view_culled_instances - culled, 2U);
    expectColor(pixels, size / 2, shadow_column, shadowed);
    expectColor(pixels, size / 2, lit_column, shadowed);
    expectLit(pixels, 4, lit_column);

    const u32 id = idAt(objectIds(), size / 2, size / 2);
    ASSERT_NE(id, 0U);
    EXPECT_EQ(scene_.resolvePick(id - 1).value_or(std::make_pair(RenderProxyHandle{}, ~0U)),
              std::make_pair(spheres, 0U));

    ASSERT_TRUE(scene_.setInstances(spheres, {shifted(Eigen::Vector3d::Zero())}));
    pixels = render(Eigen::Vector3d::Zero(), sunlight());
    expectColor(pixels, size / 2, shadow_column, shadowed);
    expectLit(pixels, size / 2, lit_column);
}

TEST_F(FrameGraphShadowTest, MovingTheViewKeepsTheStructureOfTheOpaqueRecordings) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    addSphere({0.0, 0.0, -17.0}, unlit_);
    // Outside the view from the origin, and inside it from x = 15, where the first sphere is outside.
    addSphere({15.0, 0.0, -5.0}, unlit_);
    compile();
    const auto records = [&] {
        std::vector<u64> counts;
        for (const std::string_view label : {"shadow", "depth", "forward"}) {
            const Option<FramePassTelemetry> pass = frame_->telemetry().graph.pass(label);
            counts.push_back(pass ? pass->recording_records : 0);
        }
        return counts;
    };
    expectColor(render(Eigen::Vector3d::Zero(), sunlight()), size / 2, shadow_column, shadowed);
    EXPECT_EQ(passTelemetry("forward").draws, 2U);
    const std::vector<u64> first = records();
    EXPECT_EQ(first, (std::vector<u64>{1, 1, 1}));
    const u64 culled = frame_->telemetry().scene.view_culled_proxies;
    expectColor(render({15.0, 0.0, 0.0}, sunlight()), size / 2, size / 2, sphere_color);
    EXPECT_GT(frame_->telemetry().scene.view_culled_proxies, culled);
    EXPECT_EQ(records(), first);
    expectColor(render(Eigen::Vector3d::Zero(), sunlight()), size / 2, shadow_column, shadowed);
    EXPECT_EQ(passTelemetry("forward").draws, 2U);
    EXPECT_EQ(records(), first);
}

TEST_F(FrameGraphShadowTest, ShadowsHoldAtPlanetScaleCameraPositions) {
    const Eigen::Vector3d origin(6.4e6, -2.0e6, 1.5e6);
    addFloor(origin + Eigen::Vector3d(0.0, 0.0, -20.0), lit_);
    addSphere(origin + Eigen::Vector3d(0.0, 0.0, -17.0), unlit_);
    compile();
    const Image pixels = render(origin, sunlight());
    expectColor(pixels, size / 2, shadow_column, shadowed);
    expectLit(pixels, size / 2, lit_column);
}

TEST_F(FrameGraphShadowTest, ReceiversFacingTheLightDoNotShadowThemselves) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    compile();
    // Lights tilted about x give the floor a depth gradient along the light's up axis, which a vertically mirrored
    // shadow map compares against the wrong half of the floor. Facing the light, it has no depth slope at all.
    for (const f32 tilt : {0.0F, 0.5F, -0.5F, 3.0F, -3.0F, 10.0F, -10.0F, 45.0F, -45.0F}) {
        FrameLighting lighting = sunlight();
        const f32 angle = utils::radians(tilt);
        lighting.direction = Eigen::Vector3f(0.0F, std::sin(angle), std::cos(angle));
        SCOPED_TRACE("tilt " + std::to_string(tilt));
        const Image pixels = render(Eigen::Vector3d::Zero(), lighting);
        for (const u32 row : {4U, size / 2, size - 5}) {
            expectLit(pixels, static_cast<int>(row), size / 2);
        }
    }
}

TEST_F(FrameGraphShadowTest, RejectsShadowSettingsBeyondTheCompiledCascades) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    FrameSettings settings{{size, size}};
    settings.shadows.cascades = max_shadow_cascades + 1;
    auto compiled = FrameGraph::compile(settings, scene_, geometry_, materials_);
    ASSERT_FALSE(compiled);
    EXPECT_NE(compiled.unwrap_err().find("cascades"), std::string::npos);
}

TEST_F(FrameGraphShadowTest, FrameWithoutCascadesDrawsNoShadows) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    addSphere({0.0, 0.0, -17.0}, unlit_);
    FrameSettings settings{{size, size}};
    settings.shadows.cascades = 0;
    auto compiled = FrameGraph::compile(settings, scene_, geometry_, materials_);
    ASSERT_TRUE(compiled) << compiled.unwrap_err();
    frame_ = std::move(compiled).unwrap();
    expectLit(render(Eigen::Vector3d::Zero(), sunlight()), size / 2, shadow_column);
    EXPECT_EQ(passTelemetry("shadow").draws, 0U);
    EXPECT_EQ(passTelemetry("shadow").render_scopes, 1U);
}

TEST_F(FrameGraphShadowTest, AFailedFrameKeepsNoDrawsOfRemovedProxies) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    const RenderProxyHandle sphere = addSphere({0.0, 0.0, -17.0}, unlit_);
    compile();
    expectColor(render(Eigen::Vector3d::Zero(), sunlight()), size / 2, shadow_column, shadowed);
    ASSERT_TRUE(scene_.remove(sphere));
    // The removal is consumed before the frame's shadows are fitted, which a negative distance fails.
    FrameLighting invalid = sunlight();
    invalid.shadows.distance = -1.0F;
    ASSERT_FALSE(frame_->render(cameraView(), invalid, {}, display_));
    for (auto valid : {frame_->validate(), scene_.validate()}) {
        EXPECT_TRUE(valid) << valid.unwrap_err();
    }
    expectLit(render(Eigen::Vector3d::Zero(), sunlight()), size / 2, shadow_column);
}

/// Terrain patches facing the camera on a planet large enough that a patch tens of meters across bends by well under
/// a millimeter: a patch's face is the identity, so its normal is +z, and its proxy translation is where its center
/// meets the sphere.
class FrameGraphTerrainTest : public FrameGraphShadowTest {
protected:
    static constexpr f64 planet_radius = 6.4e6;
    static constexpr u32 resolution = 8;

    /// A patch `side` meters across whose every vertex stands `height` above the sphere.
    static TerrainPatch flatPatch(f64 side, f32 height) {
        TerrainPatch patch;
        patch.extent = side / planet_radius;
        patch.radius = planet_radius;
        patch.resolution = resolution;
        patch.heights.assign(static_cast<usize>(resolution + 1) * (resolution + 1), height);
        patch.layer_weights.assign(static_cast<usize>(resolution) * resolution, {0, 0, 0, 0});
        patch.skirt_depth = 0.0F;
        return patch;
    }

    RenderProxyHandle addTerrain(TerrainPatch patch, const Eigen::Vector3d &center, MaterialInstanceHandle material) {
        auto added = geometry_.add(terrainGeometry(std::make_shared<const TerrainPatch>(std::move(patch))));
        EXPECT_TRUE(added) << added.unwrap_err();
        ProxyTransform transform;
        transform.translation = center;
        return addProxy(added.unwrap(), {material}, transform);
    }

    /// The column that sees x meters right of the view's center on a plane `distance` meters away.
    static int columnAt(f64 x, f64 distance) {
        const f64 ndc = x / (distance * std::tan(static_cast<f64>(utils::radians(30.0F))));
        return static_cast<int>((ndc + 1.0) * 0.5 * size);
    }

    /// A terrain instance whose layers are 4x4 texels of one linear color each, sampled nearest.
    Result<MaterialInstanceHandle, std::string> addSolidLayers(const std::vector<std::array<u8, 3>> &colors) {
        const std::string suffix = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
        const std::filesystem::path textures = scratch() / "layers";
        std::filesystem::create_directories(textures);
        nlohmann::json layers = nlohmann::json::array();
        for (usize layer = 0; layer < colors.size(); ++layer) {
            const std::array<u8, 3> &color = colors[layer];
            const std::string name = "layer" + std::to_string(layer) + ".png";
            if (!writePng(textures / name,
                          Image::createU8(4, 4, std::array<u8, 4>{color[0], color[1], color[2], 255}))) {
                return Err("cannot write " + name);
            }
            layers.push_back(name);
        }
        const std::string texture_id = "tests/textures/solid_layers_" + suffix;
        std::ofstream(textures / "layers.texture.json")
            << nlohmann::json{{"schema_version", texture_manifest_version},
                              {"type", "texture"},
                              {"id", texture_id},
                              {"dimension", "2d_array"},
                              {"usage", "linear"},
                              {"layers", layers},
                              {"streaming", "resident"},
                              {"mips", {{"generate", false}}},
                              {"sampler",
                               {{"min_filter", "nearest"}, {"mag_filter", "nearest"}, {"mipmap_mode", "nearest"}}}}
                   .dump(2);
        auto mounted = cookAndMount(textures);
        if (!mounted) {
            return Err(std::move(mounted).unwrap_err());
        }
        return Ok(addInstance("materials/terrain", {{"layers", texture_id}}));
    }
};

TEST_F(FrameGraphTerrainTest, FlatTerrainShadesLikeTheFloorItReplaces) {
    const RenderProxyHandle floor = addFloor({0.0, 0.0, -20.0}, lit_);
    compile();
    const Image expected = render(Eigen::Vector3d::Zero(), sunlight());
    ASSERT_TRUE(scene_.remove(floor));
    addTerrain(flatPatch(40.0, 0.0F), {0.0, 0.0, -20.0}, lit_);
    const Image terrain = render(Eigen::Vector3d::Zero(), sunlight());
    EXPECT_LT(maxDifference(expected, terrain), 2.0 / 255.0);
    EXPECT_EQ(passTelemetry("forward").draws, 1U);
    EXPECT_GE(passTelemetry("shadow").draws, 1U);
}

TEST_F(FrameGraphTerrainTest, APlanePatchShadesLikeTheFloorItReplaces) {
    const RenderProxyHandle floor = addFloor({0.0, 0.0, -20.0}, lit_);
    compile();
    const Image expected = render(Eigen::Vector3d::Zero(), sunlight());
    ASSERT_TRUE(scene_.remove(floor));
    // On a sphere of this radius the patch would bow by meters.
    TerrainPatch patch = flatPatch(40.0, 0.0F);
    patch.surface = TerrainSurface::Plane;
    patch.radius = 40.0;
    patch.extent = 1.0;
    patch.center = {0.25, -0.25};
    addTerrain(std::move(patch), {0.0, 0.0, -20.0}, lit_);
    const Image terrain = render(Eigen::Vector3d::Zero(), sunlight());
    EXPECT_LT(maxDifference(expected, terrain), 2.0 / 255.0);
}

TEST_F(FrameGraphTerrainTest, MeshesShadowTheTerrain) {
    addTerrain(flatPatch(40.0, 0.0F), {0.0, 0.0, -20.0}, lit_);
    addSphere({0.0, 0.0, -17.0}, unlit_);
    compile();
    const Image pixels = render(Eigen::Vector3d::Zero(), sunlight());
    expectColor(pixels, size / 2, shadow_column, shadowed);
    expectLit(pixels, size / 2, lit_column);
    expectLit(pixels, 4, shadow_column);
    expectLit(pixels, size - 5, shadow_column);
}

TEST_F(FrameGraphTerrainTest, TerrainLiftedByItsHeightsShadowsMeshes) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    // The patch's proxy lies in the floor; only its heights stand it 3 m in front, where its shadow reaches x = -3. The
    // corner sunk 5 m below the floor makes the heights decode from both their minimum and their range.
    TerrainPatch lifted = flatPatch(2.0, 3.0F);
    lifted.heights.front() = -5.0F;
    addTerrain(std::move(lifted), {0.0, 0.0, -20.0}, unlit_);
    compile();
    const Image pixels = render(Eigen::Vector3d::Zero(), sunlight());
    expectColor(pixels, size / 2, size / 2, sphere_color);
    expectColor(pixels, size / 2, shadow_column, shadowed);
    expectLit(pixels, size / 2, lit_column);
    expectLit(pixels, 4, shadow_column);
    expectLit(pixels, size - 5, shadow_column);
}

TEST_F(FrameGraphTerrainTest, LayerWeightsSelectTheLayerEachCellShows) {
    const std::vector<std::array<u8, 3>> colors{{64, 128, 192}, {255, 0, 0}, {192, 64, 128}, {0, 255, 0}, {0, 0, 255}};
    auto terrain = addSolidLayers(colors);
    ASSERT_TRUE(terrain) << terrain.unwrap_err();
    // Layer 0 takes what the weights leave on the left half; the right half weights layer 2 fully.
    TerrainPatch patch = flatPatch(40.0, 0.0F);
    for (u32 row = 0; row < resolution; ++row) {
        for (u32 column = resolution / 2; column < resolution; ++column) {
            patch.layer_weights[(row * resolution) + column] = {0, 255, 0, 0};
        }
    }
    addTerrain(std::move(patch), {0.0, 0.0, -20.0}, terrain.unwrap());
    compile();
    const Image pixels = render();
    const auto color = [&](usize layer) {
        return std::array<f32, 4>{colors[layer][0] / 255.0F, colors[layer][1] / 255.0F, colors[layer][2] / 255.0F,
                                  1.0F};
    };
    // Weights blend linearly between cell centers, 2.5 m either side of the halves' border.
    expectColor(pixels, size / 2, columnAt(-8.0, 20.0), color(0));
    expectColor(pixels, size / 2, columnAt(8.0, 20.0), color(2));
}

/// The maps of DefaultLit, imported as transient textures, on a wall facing the camera.
class FrameGraphSurfaceMapTest : public FrameGraphTest {
protected:
    void SetUp() override {
        FrameGraphTest::SetUp();
        wall_ = addFloor({0.0, 0.0, -20.0}, lit_);
    }

    MaterialInstanceHandle litWith(nlohmann::json overrides) {
        overrides["params"]["base_color"] = floor_color;
        return addInstance("materials/default_lit", overrides);
    }

    std::string imported(const std::string &name, const Image &image, TextureContent content) {
        auto id = importTexture(name, image, content);
        EXPECT_TRUE(id) << id.unwrap_err();
        return id ? id.unwrap() : std::string();
    }

    /// The HDR color the wall shows with `material`.
    Image renderWall(MaterialInstanceHandle material, const FrameLighting &lighting) {
        EXPECT_TRUE(scene_.setSectionMaterial(wall_, 0, material));
        return render(Eigen::Vector3d::Zero(), lighting);
    }

    RenderProxyHandle wall_;
};

TEST_F(FrameGraphSurfaceMapTest, NormalMapsTiltTheShadingNormalWithinTheUvFrame) {
    // The wall's direction of increasing u in the world; the light comes from halfway between it and the wall normal.
    const Eigen::Vector3f world_u =
        Eigen::AngleAxisf(utils::radians(90.0F), Eigen::Vector3f::UnitX()) *
        floor_mesh_->attributes().get(geometry::attributes::tangent)->get().front().head<3>();
    FrameLighting lighting;
    lighting.direction = (world_u + Eigen::Vector3f::UnitZ()).normalized();
    lighting.radiance = Eigen::Vector3f::Ones();
    // Tangent-space normals tilted 45 degrees toward +u and -u, encoded as RGB.
    const auto tilted = [](f32 toward_u) {
        const auto encode = [](f32 value) { return static_cast<u8>(std::round(((value * 0.5F) + 0.5F) * 255.0F)); };
        const f32 component = std::sqrt(0.5F);
        return Image::createU8(1, 1, std::array<u8, 3>{encode(toward_u * component), encode(0.0F), encode(component)});
    };
    const MaterialInstanceHandle toward =
        litWith({{"normal_map", imported("toward", tilted(1.0F), TextureContent::Normal)}});
    const MaterialInstanceHandle away =
        litWith({{"normal_map", imported("away", tilted(-1.0F), TextureContent::Normal)}});
    compile();
    const auto brightness = [&](MaterialInstanceHandle material) {
        return texel(renderWall(material, lighting), size / 2, size / 2).sum();
    };
    const f32 flat = brightness(lit_);
    EXPECT_GT(brightness(toward), flat * 1.2F);
    EXPECT_LT(brightness(away), flat * 0.2F);
}

TEST_F(FrameGraphSurfaceMapTest, OcclusionDimsTheAmbientLightAndEmissionAddsToIt) {
    constexpr f32 occlusion = 64.0F / 255.0F;
    constexpr f32 strength = 0.5F;
    constexpr std::array<f32, 3> emissive{0.5F, 0.25F, 0.0F};
    const MaterialInstanceHandle material =
        litWith({{"params", {{"emissive", emissive}, {"occlusion_strength", strength}}},
                 {"occlusion_map", imported("occlusion", Image::createU8(1, 1, 1, 64), TextureContent::Linear)}});
    compile();
    const f32 ambient_fraction = 1.0F + (strength * (occlusion - 1.0F));
    std::array<f32, 4> expected{0.0F, 0.0F, 0.0F, 1.0F};
    for (usize channel = 0; channel < 3; ++channel) {
        expected[channel] = (floor_color[channel] * ambient_fraction) + emissive[channel];
    }
    expectColor(renderWall(material, ambient()), size / 2, size / 2, expected);
}

TEST_F(FrameGraphSurfaceMapTest, MetallicRoughnessMapScalesTheFactorsByItsBlueAndGreenChannels) {
    // Blue 0 cancels the metallic factor and green 0.2 scales the roughness factor; red is not read.
    const Image texel_rgb = Image::createU8(1, 1, std::array<u8, 3>{255, 51, 0});
    const MaterialInstanceHandle mapped =
        litWith({{"params", {{"metallic", 1.0}, {"roughness", 1.0}}},
                 {"metallic_roughness_map", imported("metallic_roughness", texel_rgb, TextureContent::Linear)}});
    const MaterialInstanceHandle factors = litWith({{"params", {{"metallic", 0.0}, {"roughness", 0.2}}}});
    FrameLighting lighting;
    lighting.direction = Eigen::Vector3f(0.3F, 0.2F, 1.0F).normalized();
    lighting.radiance = Eigen::Vector3f::Ones();
    lighting.ambient = Eigen::Vector3f::Constant(0.2F);
    compile();
    EXPECT_LT(maxDifference(renderWall(mapped, lighting), renderWall(factors, lighting)), 1.0e-3);
}

void GLAD_API_PTR collectPushedGroup(GLenum /*source*/, GLenum type, GLuint /*id*/, GLenum /*severity*/, GLsizei length,
                                     const GLchar *message, const void *groups) {
    if (type == GL_DEBUG_TYPE_PUSH_GROUP) {
        static_cast<std::vector<std::string> *>(const_cast<void *>(groups))->emplace_back(message, length);
    }
}

/// A device that sends debug groups to GL and leaves the context's debug output to the test's callback.
struct LabelledDevice {
    test::ScopedDevicePreference preference{[](backend::DevicePreference &device) {
        device.labels = true;
        device.owns_debug_output = false;
    }};
};

class FrameGraphLabelTest : private LabelledDevice, public FrameGraphTest {};

TEST_F(FrameGraphLabelTest, ForwardDrawsGroupByMaterialInstance) {
    if (backend::devicePreference().backend != backend::DeviceBackend::OpenGL) {
        GTEST_SKIP() << "debug groups are observed through the GL context's debug output";
    }
    addFloor({0.0, 0.0, -20.0}, lit_);
    addSphere({-1.5, 0.0, -5.0}, lit_);
    addSphere({1.5, 0.0, -5.0}, unlit_);
    compile();
    const VernonRuntimeCapabilities capabilities = test::testDeviceCapabilities();
    if (!(backend::ApiVersion{4, 3} <=
          backend::ApiVersion{capabilities.api_version_major, capabilities.api_version_minor}) &&
        !SDL_GL_ExtensionSupported("GL_KHR_debug")) {
        GTEST_SKIP() << "the GL " << capabilities.api_version_major << "." << capabilities.api_version_minor
                     << " context has no debug groups: they need GL 4.3 or KHR_debug";
    }
    // The engine's GL loader resolves these only for GL 4.3 contexts; KHR_debug provides them on older ones.
    const auto message_control =
        reinterpret_cast<PFNGLDEBUGMESSAGECONTROLPROC>(SDL_GL_GetProcAddress("glDebugMessageControl"));
    const auto message_callback =
        reinterpret_cast<PFNGLDEBUGMESSAGECALLBACKPROC>(SDL_GL_GetProcAddress("glDebugMessageCallback"));
    ASSERT_NE(message_control, nullptr);
    ASSERT_NE(message_callback, nullptr);
    std::vector<std::string> groups;
    glEnable(GL_DEBUG_OUTPUT);
    glEnable(GL_DEBUG_OUTPUT_SYNCHRONOUS);
    message_control(GL_DEBUG_SOURCE_APPLICATION, GL_DEBUG_TYPE_PUSH_GROUP, GL_DONT_CARE, 0, nullptr, GL_TRUE);
    message_callback(collectPushedGroup, &groups);
    (void)render();
    message_callback(nullptr, nullptr);
    glDisable(GL_DEBUG_OUTPUT_SYNCHRONOUS);
    glDisable(GL_DEBUG_OUTPUT);

    const auto forward = std::find(groups.begin(), groups.end(), "forward");
    const auto translucent = std::find(groups.begin(), groups.end(), "translucent");
    ASSERT_NE(forward, groups.end());
    ASSERT_NE(translucent, groups.end());
    EXPECT_EQ(std::count(groups.begin(), forward, "depth"), 1);
    std::vector<std::string> materials(std::next(forward), translucent);
    std::sort(materials.begin(), materials.end());
    EXPECT_EQ(materials, (std::vector<std::string>{"tests/1", "tests/2"}));
}

TEST_F(FrameGraphTest, TableAndSceneChangesNeverRelink) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    compile();
    (void)render();
    const u64 pipeline_builds = frame_->telemetry().scene.pipeline_builds;
    const u64 instance_writes = frame_->telemetry().scene.instance_writes;

    const RenderProxyHandle sphere = addSphere({0.0, 0.0, -5.0}, unlit_);
    (void)render();
    EXPECT_EQ(frame_->telemetry().scene.instance_writes, instance_writes + 1);
    EXPECT_EQ(passTelemetry("forward").draws, 2U);
    expectStableStructure(pipeline_builds);

    const MaterialInstanceHandle red =
        addInstance("materials/default_lit", {{"params", {{"base_color", sphere_color}}}});
    ASSERT_TRUE(scene_.setSectionMaterial(sphere, 0, red));
    ASSERT_TRUE(materials_.remove(unlit_));
    const u64 material_sets = frame_->telemetry().scene.material_set_builds;
    expectColor(render(), size / 2, size / 2, sphere_color);
    EXPECT_EQ(frame_->telemetry().scene.material_set_builds, material_sets + 1);
    EXPECT_EQ(passTelemetry("forward").pipeline_binds, 1U);
    expectStableStructure(pipeline_builds);

    const u64 uploads = frame_->telemetry().scene.geometry_uploads;
    ASSERT_TRUE(geometry_.set(sphere_, wholeMesh(sphere_mesh_)));
    ProxyTransform moved = scene_.find(sphere).unwrap().get().transform;
    moved.translation.x() += 20.0;
    ASSERT_TRUE(scene_.setTransform(sphere, moved));
    expectColor(render(), size / 2, size / 2, floor_color);
    EXPECT_EQ(frame_->telemetry().scene.geometry_uploads, uploads + 1);
    EXPECT_EQ(frame_->telemetry().scene.instance_writes, instance_writes + 2);
    EXPECT_EQ(passTelemetry("forward").draws, 1U);
    EXPECT_GE(frame_->telemetry().scene.view_culled_proxies, 1U);
    expectStableStructure(pipeline_builds);

    ASSERT_TRUE(scene_.remove(sphere));
    ASSERT_TRUE(materials_.remove(red));
    ASSERT_TRUE(geometry_.remove(sphere_));
    (void)render();
    EXPECT_EQ(passTelemetry("forward").draws, 1U);
    expectStableStructure(pipeline_builds);

    ASSERT_TRUE(frame_->resize({size / 2, size / 2}));
    expectColor(render(), size / 4, size / 4, floor_color);
    expectStableStructure(pipeline_builds);
}

TEST_F(FrameGraphTest, RowsOfAKindWithoutAFrameHalfOrItsStateFailTheFrameNamingTheKind) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    compile();
    (void)render();
    for (const GeometryKindId kind : {unframedKind(), statelessKind()}) {
        auto row = geometry_.add(testing::probeGeometry(kind));
        ASSERT_TRUE(row) << row.unwrap_err();
        auto rendered = frame_->render(cameraView(), ambient(), {}, display_);
        ASSERT_FALSE(rendered) << kind->name();
        EXPECT_NE(rendered.unwrap_err().find(kind->name()), std::string::npos) << rendered.unwrap_err();
        ASSERT_TRUE(geometry_.remove(row.unwrap()));
        expectColor(render(), size / 2, size / 2, floor_color);
    }
}

TEST_F(FrameGraphTest, RegisteredFrameHalvesMirrorTheirKindsRowsAndHearOfRemovedProxies) {
    const RenderProxyHandle floor = addFloor({0.0, 0.0, -20.0}, lit_);
    compile();
    const CountedCalls before = countedCalls();
    auto row = geometry_.add(testing::probeGeometry(countedKind()));
    ASSERT_TRUE(row) << row.unwrap_err();
    (void)render();
    (void)render();
    EXPECT_EQ(countedCalls().mirrors, before.mirrors + 1) << "a row keeps its mirror until its revision changes";
    ASSERT_TRUE(geometry_.set(row.unwrap(), testing::probeGeometry(countedKind())));
    (void)render();
    EXPECT_EQ(countedCalls().mirrors, before.mirrors + 2);
    ASSERT_TRUE(scene_.remove(floor));
    (void)render();
    EXPECT_EQ(countedCalls().removed_proxies, before.removed_proxies + 1);
}

TEST_F(FrameGraphTest, SectionsOfOneGeometryDrawLikeSeparateProxies) {
    // One transform for every proxy, so the combined geometry can reproduce both: the floor faces the camera and the
    // sphere's center lands 8 units in front of it.
    const geometry::AxisAlignedBound3f &bounds = geometry_.find(sphere_).unwrap().get().value.bounds;
    ProxyTransform transform;
    transform.rotation = Eigen::AngleAxisf(utils::radians(90.0F), Eigen::Vector3f::UnitX());
    transform.translation = Eigen::Vector3d(0.0, 0.0, -20.0) - (transform.rotation * bounds.center()).cast<f64>();
    const Eigen::Vector3d camera(0.0, 0.0, -12.0);
    addProxy(floor_, {lit_}, transform);
    addProxy(sphere_, {unlit_}, transform);
    compile();
    const Image separate = render(camera);
    expectColor(separate, size / 2, size / 2, sphere_color);
    expectColor(separate, 2, 2, floor_color);

    auto both = geometry_.add(wholeMesh(combine(*floor_mesh_, *sphere_mesh_)));
    ASSERT_TRUE(both) << both.unwrap_err();
    while (!scene_.proxies().empty()) {
        ASSERT_TRUE(scene_.remove(scene_.proxies().front().handle));
    }
    addProxy(both.unwrap(), {lit_, unlit_}, transform);
    const Image sections = render(camera);
    EXPECT_EQ(passTelemetry("forward").draws, 2U);
    EXPECT_EQ(maxDifference(separate, sections), 0.0);
}

TEST_F(FrameGraphTest, MaskedSectionsShowWhatIsBehindTheirHoles) {
    auto masked = addHalfMasked();
    ASSERT_TRUE(masked) << masked.unwrap_err();
    addFloor({0.0, 0.0, -20.0}, lit_);
    addFloor({0.0, 0.0, -10.0}, masked.unwrap());
    compile();
    const Image pixels = render();
    for (const int row : {4, static_cast<int>(size / 2), static_cast<int>(size) - 5}) {
        expectColor(pixels, row, 4, floor_color);
        expectColor(pixels, row, size - 5, sphere_color);
    }
    EXPECT_EQ(passTelemetry("depth").draws, 2U);
    EXPECT_EQ(passTelemetry("depth").pipeline_binds, 2U);
    EXPECT_EQ(passTelemetry("forward").draws, 2U);
}

constexpr std::array<f32, 4> translucent_red{0.9F, 0.1F, 0.1F, 0.5F};
constexpr std::array<f32, 4> translucent_blue{0.1F, 0.1F, 0.9F, 0.5F};

TEST_F(FrameGraphTest, TranslucentSectionsCompositeBackToFront) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    const RenderProxyHandle near = addFloor({0.0, 0.0, -8.0}, addTranslucent(translucent_red));
    const RenderProxyHandle far = addFloor({0.0, 0.0, -12.0}, addTranslucent(translucent_blue));
    compile();
    expectColor(render(), size / 2, size / 2, over(translucent_red, over(translucent_blue, floor_color)));
    const FrameTelemetry telemetry = frame_->telemetry();
    EXPECT_EQ(passTelemetry("depth").draws, 1U);
    EXPECT_EQ(passTelemetry("forward").draws, 1U);
    EXPECT_EQ(passTelemetry("translucent").render_scopes, 1U);
    EXPECT_EQ(passTelemetry("translucent").draws, 2U);
    EXPECT_EQ(passTelemetry("translucent").pipeline_binds, 1U);
    const u64 pipeline_builds = telemetry.scene.pipeline_builds;

    const ProxyTransform near_transform = scene_.find(near).unwrap().get().transform;
    ASSERT_TRUE(scene_.setTransform(near, scene_.find(far).unwrap().get().transform));
    ASSERT_TRUE(scene_.setTransform(far, near_transform));
    expectColor(render(), size / 2, size / 2, over(translucent_blue, over(translucent_red, floor_color)));
    expectStableStructure(pipeline_builds);

    // Now opaque and in front, the red quad hides the blue one through its depth. It shares the floor's geometry and
    // material, so both draw as one batch.
    ASSERT_TRUE(scene_.setSectionMaterial(far, 0, lit_));
    expectColor(render(), size / 2, size / 2, floor_color);
    EXPECT_EQ(passTelemetry("translucent").draws, 1U);
    EXPECT_EQ(passTelemetry("forward").draws, 1U);
    expectStableStructure(pipeline_builds);
}

TEST_F(FrameGraphTest, TranslucentDrawsWriteNoDepthAndTieBreakBySlot) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    // Both bounds centers lie 10 units from the camera, so the lower slot draws first although it is nearer. Had it
    // written depth, the farther quad would fail its depth test wherever the two overlap.
    const RenderProxyHandle nearer = addFloor({6.0, 0.0, -8.0}, addTranslucent(translucent_blue));
    const RenderProxyHandle farther = addFloor({0.0, 0.0, -10.0}, addTranslucent(translucent_red));
    ASSERT_LT(nearer.index, farther.index);
    compile();
    const Image pixels = render();
    for (const int column : {4, static_cast<int>(size / 2), static_cast<int>(size) - 5}) {
        expectColor(pixels, size / 2, column, over(translucent_red, over(translucent_blue, floor_color)));
    }
}

TEST_F(FrameGraphTest, AdjacentEqualTranslucentSectionsDrawAsOneRun) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    const MaterialInstanceHandle blue = addTranslucent(translucent_blue);
    addFloor({0.0, 0.0, -12.0}, blue);
    const RenderProxyHandle middle = addFloor({0.0, 0.0, -10.0}, blue);
    const RenderProxyHandle near = addFloor({0.0, 0.0, -8.0}, addTranslucent(translucent_red));
    compile();
    expectColor(render(), size / 2, size / 2,
                over(translucent_red, over(translucent_blue, over(translucent_blue, floor_color))));
    EXPECT_EQ(passTelemetry("translucent").draws, 2U);

    // Between the blue quads, the red one splits their run.
    const ProxyTransform middle_transform = scene_.find(middle).unwrap().get().transform;
    ASSERT_TRUE(scene_.setTransform(middle, scene_.find(near).unwrap().get().transform));
    ASSERT_TRUE(scene_.setTransform(near, middle_transform));
    expectColor(render(), size / 2, size / 2,
                over(translucent_blue, over(translucent_red, over(translucent_blue, floor_color))));
    EXPECT_EQ(passTelemetry("translucent").draws, 3U);
}

TEST_F(FrameGraphTest, AdditiveSectionsBrightenAndBlendedSectionsKeepObjectIds) {
    const RenderProxyHandle floor = addFloor({0.0, 0.0, -20.0}, lit_);
    constexpr std::array<f32, 4> glow{0.5F, 0.25F, 0.125F, 0.5F};
    const RenderProxyHandle additive =
        addFloor({0.0, 0.0, -10.0}, addInstance("materials/unlit_additive", {{"params", {{"color", glow}}}}));
    const std::array<f32, 4> glass{sphere_color[0], sphere_color[1], sphere_color[2], 0.5F};
    const RenderProxyHandle sphere = addSphere({0.0, 0.0, -5.0}, addTranslucent(glass));
    for (const RenderProxyHandle proxy : {floor, additive, sphere}) {
        ASSERT_TRUE(scene_.setFlags(proxy, ProxyFlags::Visible | ProxyFlags::Selectable));
    }
    compile();
    const Image pixels = render();
    std::array<f32, 4> brightened{0.0F, 0.0F, 0.0F, 1.0F};
    for (usize channel = 0; channel < 3; ++channel) {
        brightened[channel] = floor_color[channel] + (glow[channel] * glow[3]);
    }
    expectColor(pixels, 2, 2, brightened);
    expectColor(pixels, size / 2, size / 2, over(glass, brightened));
    EXPECT_EQ(passTelemetry("translucent").draws, 2U);
    EXPECT_EQ(passTelemetry("translucent").pipeline_binds, 2U);

    const std::vector<u32> ids = objectIds();
    EXPECT_EQ(idAt(ids, size / 2, size / 2), floor.index + 1);
    EXPECT_EQ(idAt(ids, 2, 2), floor.index + 1);
}

TEST_F(FrameGraphTest, EmptyFramesClearPreviousContent) {
    compile();
    expectColor(render(), size / 2, size / 2, {0.0F, 0.0F, 0.0F, 0.0F});
    EXPECT_EQ(passTelemetry("forward").draws, 0U);

    const RenderProxyHandle sphere = addSphere({0.0, 0.0, -5.0}, unlit_);
    expectColor(render(), size / 2, size / 2, sphere_color);
    ASSERT_TRUE(scene_.remove(sphere));
    expectColor(render(), size / 2, size / 2, {0.0F, 0.0F, 0.0F, 0.0F});
    EXPECT_EQ(passTelemetry("depth").draws, 0U);
}

TEST_F(FrameGraphTest, DynamicGeometryWritesRewriteItsBuffersInPlace) {
    GeometryDesc desc = wholeMesh(sphere_mesh_);
    desc.usage = GeometryUsage::Dynamic;
    const GeometryHandle dynamic = geometry_.add(desc).unwrap();
    const geometry::AxisAlignedBound3f bounds = geometry_.find(dynamic).unwrap().get().value.bounds;
    ProxyTransform transform;
    transform.translation = Eigen::Vector3d(0.0, 0.0, -5.0) - bounds.center().cast<f64>();
    const RenderProxyHandle proxy = addProxy(dynamic, {unlit_}, transform);
    compile();
    expectColor(render(), size / 2, size / 2, sphere_color);
    const SceneTelemetry before = frame_->telemetry().scene;

    // Each write is rendered, and returns the bytes its upload took.
    const auto write = [&](const geometry::SurfaceMesh &mesh, const std::array<f32, 4> &center) {
        const u64 bytes = frame_->telemetry().scene.geometry_write_bytes;
        EXPECT_TRUE(geometry_.write(dynamic, meshInput(std::make_shared<const geometry::SurfaceMesh>(mesh))));
        EXPECT_TRUE(scene_.setGeometry(proxy, dynamic, geometry_.find(dynamic).unwrap().get().value.bounds, {unlit_}));
        expectColor(render(), size / 2, size / 2, center);
        EXPECT_EQ(passTelemetry("forward").draws, 1U);
        return frame_->telemetry().scene.geometry_write_bytes - bytes;
    };
    const u64 corners = sphere_mesh_->cornerCount();
    // Moved aside by one and a half widths, so the view's center shows the cleared background.
    geometry::SurfaceMesh moved = *sphere_mesh_;
    for (Eigen::Vector3f &position : moved.attributes().writable(geometry::attributes::position).unwrap().get()) {
        position.x() += 1.5F * bounds.sizes().x();
    }
    EXPECT_EQ(write(moved, {0.0F, 0.0F, 0.0F, 0.0F}), corners * sizeof(Eigen::Vector3f));

    // One point's corners take one new normal, so they keep sharing their vertices and only their rows upload.
    geometry::SurfaceMesh turned = moved;
    const geometry::PointIndex point = turned.cornerPoint(geometry::CornerIndex(0));
    std::vector<u32> point_corners;
    for (const geometry::CornerIndex corner : turned.corners()) {
        if (turned.cornerPoint(corner) == point) {
            point_corners.push_back(corner.value);
        }
    }
    ASSERT_TRUE(turned.attributes().set(geometry::attributes::normal, point_corners,
                                        std::vector<Eigen::Vector3f>(point_corners.size(), Eigen::Vector3f::UnitX())));
    EXPECT_EQ(write(turned, {0.0F, 0.0F, 0.0F, 0.0F}), point_corners.size() * sizeof(Eigen::Vector3f));

    // The original never held the turned normals' revision, so its normals upload whole with its positions.
    EXPECT_EQ(write(*sphere_mesh_, sphere_color), corners * 2 * sizeof(Eigen::Vector3f));
    EXPECT_EQ(frame_->telemetry().scene.geometry_writes, before.geometry_writes + 3);
    EXPECT_EQ(frame_->telemetry().scene.geometry_uploads, before.geometry_uploads);
}

TEST_F(FrameGraphTest, ObjectIdsNameTheNearestSelectableProxy) {
    const RenderProxyHandle floor = addFloor({0.0, 0.0, -20.0}, lit_);
    const RenderProxyHandle sphere = addSphere({0.0, 0.0, -5.0}, unlit_);
    constexpr ProxyFlags selectable = ProxyFlags::Visible | ProxyFlags::Selectable;
    ASSERT_TRUE(scene_.setFlags(floor, selectable));
    ASSERT_TRUE(scene_.setFlags(sphere, selectable));
    compile();
    (void)render();
    std::vector<u32> ids = objectIds();
    EXPECT_EQ(idAt(ids, size / 2, size / 2), sphere.index + 1);
    EXPECT_EQ(idAt(ids, 2, 2), floor.index + 1);
    EXPECT_EQ(idAt(ids, size - 3, size - 3), floor.index + 1);

    // A proxy that is not selectable still hides what is behind it.
    const u64 instance_writes = frame_->telemetry().scene.instance_writes;
    ASSERT_TRUE(scene_.setFlags(sphere, ProxyFlags::Visible));
    (void)render();
    EXPECT_EQ(frame_->telemetry().scene.instance_writes, instance_writes + 1);
    ids = objectIds();
    EXPECT_EQ(idAt(ids, size / 2, size / 2), 0U);
    EXPECT_EQ(idAt(ids, 2, 2), floor.index + 1);

    ASSERT_TRUE(scene_.remove(floor));
    ASSERT_TRUE(scene_.remove(sphere));
    (void)render();
    ids = objectIds();
    EXPECT_TRUE(std::all_of(ids.begin(), ids.end(), [](u32 id) { return id == 0; }));
}

TEST_F(FrameGraphTest, ObjectMotionIsWhatMovingProxiesAddToTheCamerasMotion) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    const Eigen::Vector3d at{0.0, 0.0, -5.0};
    const RenderProxyHandle sphere = addSphere(at, unlit_);
    compile();
    (void)render();
    const auto still = [&] {
        const Image m = objectMotion();
        for (usize i = 0; i < m.valueCount(); ++i) {
            if (m.dataF32()[i] != 0.0F) {
                return false;
            }
        }
        return true;
    };
    EXPECT_TRUE(still());

    // The camera's own motion is the temporal resolve's to reproject, so it moves no object.
    (void)render({0.25, 0.0, 0.0});
    EXPECT_TRUE(still());

    // 0.5 m right, 4 m from the camera with a 60 degree view, the sphere's front moves 0.108 of the width: its texels
    // reach back left to where it was, and the floor stays still.
    ProxyTransform moved = scene_.find(sphere).unwrap().get().transform;
    moved.translation.x() += 0.5;
    ASSERT_TRUE(scene_.setTransform(sphere, moved));
    (void)render({0.25, 0.0, 0.0});
    const Image motion = objectMotion();
    const auto front = motion.atF32<2>(size / 2, size / 2 + 4);
    EXPECT_NEAR(front[0], -0.108F, 0.01F);
    EXPECT_NEAR(front[1], 0.0F, 1e-3F);
    EXPECT_EQ(motion.atF32<2>(2, 2), (std::array<f32, 2>{0.0F, 0.0F}));

    // The frame after it stops, nothing moves.
    (void)render({0.25, 0.0, 0.0});
    EXPECT_TRUE(still());
}

TEST_F(FrameGraphTest, ProxiesOfOneGeometryAndMaterialDrawAsOneBatch) {
    constexpr ProxyFlags selectable = ProxyFlags::Visible | ProxyFlags::Selectable;
    // 8 units away, a unit sphere covers about 14 columns; these lie 3 units apart, centered on columns 11, 32 and 53.
    std::vector<RenderProxyHandle> spheres;
    for (const f64 x : {-3.0, 0.0, 3.0}) {
        spheres.push_back(addSphere({x, 0.0, -8.0}, unlit_));
        ASSERT_TRUE(scene_.setFlags(spheres.back(), selectable));
    }
    compile();
    const auto records = [&] {
        std::vector<u64> counts;
        for (const std::string_view label : {"depth", "forward"}) {
            const Option<FramePassTelemetry> pass = frame_->telemetry().graph.pass(label);
            counts.push_back(pass ? pass->recording_records : 0);
        }
        return counts;
    };
    constexpr std::array<f32, 4> background{0.0F, 0.0F, 0.0F, 0.0F};
    const Image pixels = render();
    std::vector<u32> ids = objectIds();
    for (usize index = 0; index < spheres.size(); ++index) {
        const auto column = static_cast<int>(11 + (21 * index));
        expectColor(pixels, size / 2, column, sphere_color);
        EXPECT_EQ(idAt(ids, size / 2, column), spheres[index].index + 1) << index;
    }
    expectColor(pixels, size / 2, 21, background);
    EXPECT_EQ(passTelemetry("depth").draws, 1U);
    EXPECT_EQ(passTelemetry("forward").draws, 1U);
    const SceneTelemetry before = frame_->telemetry().scene;
    const std::vector<u64> first = records();

    // Raised by 2.5 units, the last sphere centers on row 15; only its row is rewritten.
    ProxyTransform raised = scene_.find(spheres[2]).unwrap().get().transform;
    raised.translation.y() += 2.5;
    ASSERT_TRUE(scene_.setTransform(spheres[2], raised));
    Image moved = render();
    expectColor(moved, size / 2, 53, background);
    expectColor(moved, 15, 53, sphere_color);
    expectColor(moved, size / 2, 11, sphere_color);
    EXPECT_EQ(passTelemetry("forward").draws, 1U);
    EXPECT_EQ(frame_->telemetry().scene.instance_writes, before.instance_writes + 1);
    EXPECT_EQ(frame_->telemetry().scene.batch_builds, before.batch_builds);
    EXPECT_EQ(records(), first);

    // From x = 4 the first sphere's bounds leave the view, so the drawn rows start at the second, now on column 4.
    const u64 culled = frame_->telemetry().scene.view_culled_proxies;
    moved = render({4.0, 0.0, 0.0});
    ids = objectIds();
    expectColor(moved, size / 2, 4, sphere_color);
    expectColor(moved, 15, 25, sphere_color);
    EXPECT_EQ(idAt(ids, size / 2, 4), spheres[1].index + 1);
    EXPECT_EQ(idAt(ids, 15, 25), spheres[2].index + 1);
    EXPECT_GT(frame_->telemetry().scene.view_culled_proxies, culled);
    EXPECT_EQ(passTelemetry("forward").draws, 1U);
    EXPECT_EQ(frame_->telemetry().scene.batch_builds, before.batch_builds);
    EXPECT_EQ(records(), first);

    // Every sphere culled draws nothing through the same recordings.
    expectColor(render({30.0, 0.0, 0.0}), size / 2, size / 2, background);
    EXPECT_EQ(passTelemetry("forward").draws, 0U);
    EXPECT_EQ(records(), first);
    expectStableStructure(before.pipeline_builds);
}

TEST_F(FrameGraphTest, PlanetScalePositionsRenderLikeTheOrigin) {
    // A directional light, so shading depends on the reconstructed normals and positions, not only on coverage.
    FrameLighting lighting;
    lighting.direction = Eigen::Vector3f(0.3F, 0.8F, 0.5F).normalized();
    lighting.radiance = Eigen::Vector3f::Constant(0.8F);
    lighting.ambient = Eigen::Vector3f::Constant(0.1F);
    // Shadow texel grids are anchored in the world, so penumbrae sample them at a different phase here.
    lighting.shadows.distance = 0.0F;
    const auto image = [&](const Eigen::Vector3d &camera) {
        scene_ = RenderScene();
        addFloor(camera + Eigen::Vector3d(0.0, 0.0, -20.0), lit_);
        addSphere(camera + Eigen::Vector3d(0.3, -1.3, -10.0), lit_);
        compile();
        return render(camera, lighting);
    };
    const Image origin = image(Eigen::Vector3d::Zero());
    // 6371 km up, where an f32 coordinate is quantized to 0.5 m: without the low halves the sphere would land 0.3 m
    // off its true height.
    const Image planet = image({1000.37, 6371000.21, 1234.567});
    EXPECT_LE(maxDifference(origin, planet), 1.0 / 255.0);
}

TEST_F(FrameGraphTest, EveryFrameInFlightShowsItsOwnLightingAndTransforms) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    const RenderProxyHandle sphere = addSphere({-1.5, 0.0, -5.0}, unlit_);
    const ProxyTransform left = scene_.find(sphere).unwrap().get().transform;
    compile();

    // Frame f moves the sphere to the left or right, which rebuilds its object set and releases the previous one
    // while that frame is pending, and binds its own ambient level. No frame is waited for until all are rendered;
    // then each display must equal its frame rendered alone. The exposure is fixed, so no frame depends on another.
    static constexpr u32 frames = 64;
    constexpr int left_column = 15;
    constexpr int right_column = 48;
    FramePost post;
    post.exposure.mode = ExposureMode::Fixed;
    const auto ambient_level = [](u32 frame) { return static_cast<f32>(frame + 1) / static_cast<f32>(frames); };
    const auto prepare = [&](u32 frame) {
        ProxyTransform transform = left;
        transform.translation.x() += frame % 2 != 0 ? 3.0 : 0.0;
        EXPECT_TRUE(scene_.setTransform(sphere, transform));
        FrameLighting lighting;
        lighting.ambient = Eigen::Vector3f::Constant(ambient_level(frame));
        return lighting;
    };
    std::vector<Texture2D> displays(frames);
    const Texture2DDescriptor descriptor = display_.descriptor();
    for (u32 frame = 0; frame < frames; ++frame) {
        const FrameLighting lighting = prepare(frame);
        ASSERT_TRUE(displays[frame].createTexture(defaultResidentStorage(), descriptor, {}));
        auto rendered = frame_->render(cameraView(), lighting, post, displays[frame]);
        ASSERT_TRUE(rendered) << rendered.unwrap_err();
        auto valid = frame_->validate();
        ASSERT_TRUE(valid) << valid.unwrap_err();
    }
    auto finished = frame_->finish();
    ASSERT_TRUE(finished) << finished.unwrap_err();

    for (u32 frame = 0; frame < frames; ++frame) {
        SCOPED_TRACE("frame " + std::to_string(frame));
        auto pipelined = captureTexture(displays[frame]);
        ASSERT_TRUE(pipelined) << pipelined.unwrap_err();
        const Image alone = renderDisplay(cameraView(), prepare(frame), post);
        EXPECT_EQ(maxDifference(pipelined.unwrap(), alone), 0.0);
        auto hdr = captureFloatTexels(frame_->hdrColor());
        ASSERT_TRUE(hdr) << hdr.unwrap_err();
        const f32 ambient = ambient_level(frame);
        const std::array<f32, 4> lit_floor{floor_color[0] * ambient, floor_color[1] * ambient, floor_color[2] * ambient,
                                           1.0F};
        const bool right = frame % 2 != 0;
        expectColor(hdr.unwrap(), size / 2, right ? right_column : left_column, sphere_color);
        expectColor(hdr.unwrap(), size / 2, right ? left_column : right_column, lit_floor);
    }
}

/// Skies over the default planet, whose surface passes through the origin with +y up. The sun's illuminance outside
/// the atmosphere is 1 and there is no ambient light, so what the sky adds stands out.
class FrameGraphSkyTest : public FrameGraphTest {
protected:
    void compileSky(SkyKind sky, Option<FrameTier> tier = none) {
        FrameSettings settings{{size, size}};
        settings.sky = sky;
        settings.tier = tier;
        auto compiled = FrameGraph::compile(settings, scene_, geometry_, materials_);
        ASSERT_TRUE(compiled) << compiled.unwrap_err();
        frame_ = std::move(compiled).unwrap();
    }

    /// Looks along `forward` with `up` toward row 0, over a vertical field of view of `fov` degrees.
    static FrameView lookingAlong(const Eigen::Vector3d &position, const Eigen::Vector3f &forward,
                                  const Eigen::Vector3f &up = Eigen::Vector3f::UnitY(), f32 fov = 60.0F) {
        const Eigen::Vector3f back = -forward.normalized();
        const Eigen::Vector3f right = up.cross(back).normalized();
        FrameView view;
        view.position = position;
        view.view.block<1, 3>(0, 0) = right.transpose();
        view.view.block<1, 3>(1, 0) = back.cross(right).transpose();
        view.view.block<1, 3>(2, 0) = back.transpose();
        view.projection = render::perspective(utils::radians(fov), 1.0F, 1.0F, 2.0e5F);
        return view;
    }

    /// The sun `elevation` degrees above the horizon toward `horizontal`.
    static FrameLighting sunAt(f32 elevation, const Eigen::Vector3f &horizontal = -Eigen::Vector3f::UnitZ()) {
        FrameLighting lighting;
        const f32 angle = utils::radians(elevation);
        lighting.direction = (horizontal.normalized() * std::cos(angle)) + (Eigen::Vector3f::UnitY() * std::sin(angle));
        lighting.radiance = Eigen::Vector3f::Ones();
        return lighting;
    }

    static void expectNear(const Color &actual, const Color &expected, f32 tolerance, const std::string &where) {
        EXPECT_TRUE(actual.isApprox(expected, tolerance))
            << where << ": " << actual.transpose() << " vs " << expected.transpose();
    }

    /// A cube map holding one color per face, in +x, -x, +y, -y, +z, -z order. Seamless filtering blends a face with
    /// its neighbors within half a texel of its edges, so faces are wide enough for a 60 degree view's corners.
    static TextureCubeMap uniformCubeMap(const std::array<Color, texture_cube_face_count> &colors) {
        constexpr u32 face_size = 16;
        TextureCubeMapDescriptor descriptor;
        descriptor.size = {face_size};
        descriptor.format = TextureFormat::RGBA32Float;
        std::array<std::vector<f32>, texture_cube_face_count> texels;
        std::array<TextureCubeUploadDescriptor, texture_cube_face_count> faces{};
        for (usize face = 0; face < faces.size(); ++face) {
            for (u32 texel = 0; texel < face_size * face_size; ++texel) {
                texels[face].insert(texels[face].end(), {colors[face].x(), colors[face].y(), colors[face].z(), 1.0F});
            }
            faces[face].array_layer = static_cast<u32>(face);
            faces[face].size = {face_size, face_size};
            faces[face].data_type = TextureDataType::Float32;
            faces[face].data = texels[face].data();
        }
        TextureCubeMap cube_map;
        EXPECT_TRUE(cube_map.createTexture(defaultResidentStorage(), descriptor, {faces.data(), faces.size()}));
        return cube_map;
    }

    static constexpr int center = size / 2;
};

TEST_F(FrameGraphSkyTest, CubeMapSkyShowsTheFaceEachViewRayLeavesThrough) {
    const std::array<Color, texture_cube_face_count> faces{Color(1, 0, 0), Color(0, 1, 0), Color(0, 0, 1),
                                                           Color(1, 1, 0), Color(0, 1, 1), Color(1, 0, 1)};
    addSphere({0.0, 0.0, -5.0}, unlit_);
    compileSky(SkyKind::CubeMap);
    FrameLighting lighting = ambient();
    lighting.sky.cube_map = uniformCubeMap(faces);
    const Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    Image hdr = renderHdr(lookingAlong(origin, -Eigen::Vector3f::UnitZ()), lighting);
    expectNear(texel(hdr, center, center), Color(sphere_color[0], sphere_color[1], sphere_color[2]), 1e-3F, "sphere");
    constexpr int edge = static_cast<int>(size) - 3;
    for (const auto [row, column] : {std::pair{2, 2}, std::pair{2, edge}, std::pair{edge, 2}}) {
        expectNear(texel(hdr, row, column), faces[5], 1e-3F, "-z corner");
    }
    const std::array<std::pair<Eigen::Vector3f, usize>, 3> directions{
        {{Eigen::Vector3f::UnitX(), 0}, {-Eigen::Vector3f::UnitX(), 1}, {Eigen::Vector3f::UnitZ(), 4}}};
    for (const auto &[forward, face] : directions) {
        hdr = renderHdr(lookingAlong(origin, forward), lighting);
        expectNear(texel(hdr, center, center), faces[face], 1e-3F, "face " + std::to_string(face));
    }
    hdr = renderHdr(lookingAlong(origin, Eigen::Vector3f::UnitY(), Eigen::Vector3f::UnitZ()), lighting);
    expectNear(texel(hdr, center, center), faces[2], 1e-3F, "+y");
    hdr = renderHdr(lookingAlong(origin, -Eigen::Vector3f::UnitY(), Eigen::Vector3f::UnitZ()), lighting);
    expectNear(texel(hdr, center, center), faces[3], 1e-3F, "-y");
    // Wide enough that the image's edges look 60 degrees off -z: up is row 0 and right is the last column.
    hdr = renderHdr(lookingAlong(origin, -Eigen::Vector3f::UnitZ(), Eigen::Vector3f::UnitY(), 120.0F), lighting);
    expectNear(texel(hdr, 2, center), faces[2], 1e-3F, "top");
    expectNear(texel(hdr, edge, center), faces[3], 1e-3F, "bottom");
    expectNear(texel(hdr, center, 2), faces[1], 1e-3F, "left");
    expectNear(texel(hdr, center, edge), faces[0], 1e-3F, "right");

    const u64 pipeline_builds = frame_->telemetry().scene.pipeline_builds;

    // Another cube map is rebound, never relinked.
    const Color grey = Color::Constant(0.5F);
    lighting.sky.cube_map = uniformCubeMap({grey, grey, grey, grey, grey, grey});
    hdr = renderHdr(lookingAlong(origin, -Eigen::Vector3f::UnitZ()), lighting);
    expectNear(texel(hdr, 2, 2), grey, 1e-3F, "swapped");
    expectStableStructure(pipeline_builds);
}

TEST_F(FrameGraphSkyTest, CubeMapSkyRequiresACubeMap) {
    compileSky(SkyKind::CubeMap);
    auto rendered = frame_->render(cameraView(), ambient(), {}, display_);
    ASSERT_FALSE(rendered);
    EXPECT_NE(rendered.unwrap_err().find("cube map"), std::string::npos) << rendered.unwrap_err();
}

TEST_F(FrameGraphSkyTest, CubeMapSkyLightsSurfacesWithItsIrradianceAndReflection) {
    // A lit wall facing the camera along +z, with neither sun nor ambient light.
    addFloor({0.0, 0.0, -20.0}, lit_);
    compileSky(SkyKind::CubeMap);
    const Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    const FrameView view = lookingAlong(origin, -Eigen::Vector3f::UnitZ());
    FrameLighting lighting;
    constexpr f32 radiance = 0.5F;
    const Color grey = Color::Constant(radiance);
    lighting.sky.cube_map = uniformCubeMap({grey, grey, grey, grey, grey, grey});
    expectNear(texel(renderHdr(view, lighting), center, center), Color::Zero(), 1e-6F, "no sky light");

    // Order-2 harmonics hold a uniform sky exactly: irradiance pi L, so the diffuse part is the albedo times L. The
    // dielectric reflection adds the same grey to every channel.
    lighting.sky_light = 1.0F;
    const Color lit = texel(renderHdr(view, lighting), center, center);
    const Color diffuse = Color(floor_color[0], floor_color[1], floor_color[2]) * radiance;
    const Color reflected = lit - diffuse;
    EXPECT_GT(reflected.minCoeff(), 0.0F) << lit.transpose();
    EXPECT_LT(reflected.maxCoeff(), 0.1F * radiance) << lit.transpose();
    EXPECT_NEAR(reflected.maxCoeff() - reflected.minCoeff(), 0.0F, 2e-3F) << lit.transpose();

    // A sky bright only behind the camera, where the wall faces, lights it more than one bright only behind the wall.
    const Color black = Color::Zero();
    const Color white = Color::Ones();
    lighting.sky.cube_map = uniformCubeMap({black, black, black, black, white, black});
    const f32 facing = texel(renderHdr(view, lighting), center, center).sum();
    lighting.sky.cube_map = uniformCubeMap({black, black, black, black, black, white});
    const f32 behind = texel(renderHdr(view, lighting), center, center).sum();
    EXPECT_GT(facing, 4.0F * behind) << facing << " vs " << behind;
}

TEST_F(FrameGraphSkyTest, HeightFogBlendsSurfacesTowardTheSkyByTheirOpticalDepth) {
    constexpr f64 distance = 100.0;
    const Color unlit(sphere_color[0], sphere_color[1], sphere_color[2]);
    const Color sky(0.2F, 0.4F, 0.8F);
    FrameLighting lighting;
    lighting.sky.cube_map = uniformCubeMap({sky, sky, sky, sky, sky, sky});
    lighting.sky.fog.up = Eigen::Vector3f::UnitY();
    lighting.sky.fog.falloff = 0.02F;
    const Eigen::Vector3d ground = Eigen::Vector3d::Zero();
    const RenderProxyHandle wall = addWall(ground, distance, unlit_);
    compileSky(SkyKind::CubeMap);
    // The wall stays `distance` ahead of the camera. The four central texels' rays rise and dip by the same half
    // texel, so their mean cancels the first-order change in optical depth.
    const auto fogged = [&](const Eigen::Vector3d &camera) {
        ProxyTransform transform = scene_.find(wall).unwrap().get().transform;
        transform.translation = camera - Eigen::Vector3d(0.0, 0.0, distance);
        EXPECT_TRUE(scene_.setTransform(wall, transform));
        const Image hdr = renderHdr(lookingAlong(camera, -Eigen::Vector3f::UnitZ()), lighting);
        return Color((texel(hdr, center - 1, center - 1) + texel(hdr, center - 1, center) +
                      texel(hdr, center, center - 1) + texel(hdr, center, center)) *
                     0.25F);
    };
    expectNear(fogged(ground), unlit, 1e-3F, "no fog");

    // The view ray to the wall's center stays at the camera's height, so its optical depth is the density there
    // times the distance; the density divides by e every 1 / falloff meters up.
    lighting.sky.fog.density = 0.01F;
    const auto blended = [&](f64 density) {
        const auto transmittance = static_cast<f32>(std::exp(-density * distance));
        return Color((unlit * transmittance) + (sky * (1.0F - transmittance)));
    };
    expectNear(fogged(ground), blended(0.01), 2e-3F, "on the ground");
    expectNear(fogged({0.0, 50.0, 0.0}), blended(0.01 * std::exp(-1.0)), 2e-3F, "50 m up");

    lighting.sky.fog.falloff = 0.0F;
    auto rendered = frame_->render(lookingAlong(ground, -Eigen::Vector3f::UnitZ()), lighting, {}, display_);
    ASSERT_FALSE(rendered);
    EXPECT_NE(rendered.unwrap_err().find("fog"), std::string::npos) << rendered.unwrap_err();
    auto finished = frame_->finish();
    EXPECT_TRUE(finished) << finished.unwrap_err();
}

TEST_F(FrameGraphSkyTest, AtmosphereIsBlueOverheadAtNoonAndRedTowardTheSettingSun) {
    compileSky(SkyKind::Atmosphere);
    const Eigen::Vector3d ground(0.0, 2.0, 0.0);
    const Image noon = renderHdr(lookingAlong(ground, Eigen::Vector3f::UnitY(), Eigen::Vector3f::UnitZ()), sunAt(60));
    const Color zenith = texel(noon, center, center);
    EXPECT_GT(zenith.z(), 1.5F * zenith.y()) << zenith.transpose();
    EXPECT_GT(zenith.y(), 1.2F * zenith.x()) << zenith.transpose();
    EXPECT_GT(zenith.x(), 0.0F) << zenith.transpose();

    // Toward the sun, 10 degrees above the horizon while it sits on it.
    const Eigen::Vector3f toward(0.0F, std::sin(utils::radians(10.0F)), -std::cos(utils::radians(10.0F)));
    const Image sunset = renderHdr(lookingAlong(ground, toward), sunAt(1));
    const Color glow = texel(sunset, center, center);
    EXPECT_GT(glow.x(), glow.z()) << glow.transpose();
    // The same direction at noon is bluer: the setting sun's light crossed far more air.
    const Color day = texel(renderHdr(lookingAlong(ground, toward), sunAt(60)), center, center);
    EXPECT_GT(day.z() / day.x(), 2.0F * glow.z() / glow.x()) << day.transpose() << " vs " << glow.transpose();
}

TEST_F(FrameGraphSkyTest, AtmosphereShowsTheSunDiskThroughItsTransmittance) {
    compileSky(SkyKind::Atmosphere);
    const Eigen::Vector3d ground(0.0, 2.0, 0.0);
    const FrameLighting lighting = sunAt(30);
    const Image hdr = renderHdr(lookingAlong(ground, lighting.direction, Eigen::Vector3f::UnitY(), 1.0F), lighting);
    // The disk's luminance is the transmitted illuminance over its solid angle; the sky around it adds the rest.
    const FrameSky sky;
    const Eigen::Vector3d transmitted = sky.atmosphere.transmittanceToTop(2.0e-3, std::sin(utils::radians(30.0F))) /
                                        (2.0 * EIGEN_PI * (1.0 - std::cos(sky.sun_angular_radius)));
    const Color disk = texel(hdr, center, center);
    const Color around = texel(hdr, 2, 2);
    for (Eigen::Index channel = 0; channel < 3; ++channel) {
        EXPECT_NEAR(disk[channel] - around[channel], transmitted[channel], 0.02 * transmitted[channel]) << channel;
    }
}

TEST_F(FrameGraphSkyTest, AtmosphereSeenFromOrbitIsALimbAgainstBlackSpace) {
    compileSky(SkyKind::Atmosphere);
    // 2000 km up, looking 40 degrees below the horizontal through a 5 degree view: the atmosphere's top grazes
    // 0.60 degrees above the view's center and the ground's horizon 0.47 degrees below it.
    const FrameSky sky;
    const f64 altitude = 2000.0;
    const Eigen::Vector3d orbit(0.0, altitude * 1.0e3, 0.0);
    const f32 pitch = utils::radians(40.0F);
    const Eigen::Vector3f forward(0.0F, -std::sin(pitch), -std::cos(pitch));
    const Eigen::Vector3f up(0.0F, std::cos(pitch), -std::sin(pitch));
    FrameLighting lighting = sunAt(90);
    const Image hdr = renderHdr(lookingAlong(orbit, forward, up, 5.0F), lighting);
    const f64 radius = sky.atmosphere.bottom_radius + altitude;
    const auto row_of = [&](f64 depression) {
        const f64 offset = std::tan(depression - pitch) / std::tan(utils::radians(2.5));
        return static_cast<int>(std::floor(center + (offset * center)));
    };
    const int top_row = row_of(std::acos(sky.atmosphere.top_radius / radius));
    const int horizon_row = row_of(std::acos(sky.atmosphere.bottom_radius / radius));
    ASSERT_LT(top_row + 3, horizon_row - 2);
    for (int row = 0; row < top_row - 1; ++row) {
        EXPECT_EQ(texel(hdr, row, center), Color::Zero()) << row;
    }
    const Color limb = texel(hdr, horizon_row - 2, center);
    EXPECT_GT(limb.z(), limb.x()) << limb.transpose();
    EXPECT_GT(limb.z(), 1e-3F) << limb.transpose();
    // The sunlit ground below the horizon, seen through the whole atmosphere.
    EXPECT_GT(texel(hdr, size - 3, center).minCoeff(), 1e-3F);
}

TEST_F(FrameGraphSkyTest, AerialPerspectiveHazesSurfacesWithTheirDistance) {
    const Eigen::Vector3d camera(0.0, 2.0, 0.0);
    const MaterialInstanceHandle black = unlitColor({0.0F, 0.0F, 0.0F, 1.0F});
    const MaterialInstanceHandle white = unlitColor({1.0F, 1.0F, 1.0F, 1.0F});
    const auto seen = [&](f64 distance, MaterialInstanceHandle material) {
        scene_ = RenderScene();
        addWall(camera, distance, material);
        compileSky(SkyKind::Atmosphere);
        return texel(renderHdr(lookingAlong(camera, -Eigen::Vector3f::UnitZ()), sunAt(45)), center, center);
    };
    // A black wall shows only the light scattered toward the camera in front of it, which grows with distance.
    Color previous = Color::Zero();
    for (const f64 distance : {200.0, 2000.0, 10000.0, 40000.0}) {
        const Color haze = seen(distance, black);
        EXPECT_GT(haze.z(), previous.z() * 1.5F) << distance << ": " << haze.transpose();
        EXPECT_GT(haze.z(), haze.x()) << distance;
        previous = haze;
    }
    // A white wall keeps the mean transmittance of the air in front of it.
    const Color far_white = seen(40000.0, white) - seen(40000.0, black);
    expectNear(far_white, Color::Constant(far_white.mean()), 2e-3F, "far white");
    EXPECT_LT(far_white.mean(), 0.9F);
    EXPECT_GT(far_white.mean(), 0.2F);
    const Color near_white = seen(20.0, white) - seen(20.0, black);
    expectNear(near_white, Color::Ones(), 2e-3F, "near white");
}

TEST_F(FrameGraphSkyTest, CompatibilityTierAerialPerspectiveMatchesTheHighTiersVolume) {
    VERNON_REQUIRE_DEVICE(supports_compute);
    const Eigen::Vector3d camera(0.0, 2.0, 0.0);
    const MaterialInstanceHandle grey = unlitColor({0.5F, 0.5F, 0.5F, 1.0F});
    const auto hazed = [&](f64 distance, FrameTier tier) {
        scene_ = RenderScene();
        addWall(camera, distance, grey);
        compileSky(SkyKind::Atmosphere, tier);
        EXPECT_EQ(frame_->tier(), tier);
        return renderHdr(lookingAlong(camera, -Eigen::Vector3f::UnitZ()), sunAt(45));
    };
    // From the first slice, through slices between their centers, to beyond the last slice's end at 124 km.
    for (const f64 distance : {200.0, 2000.0, 10000.0, 40000.0, 150000.0}) {
        const Image high = hazed(distance, FrameTier::High);
        const Image compatibility = hazed(distance, FrameTier::Compatibility);
        // A few RGBA16Float steps: both hold the same sums, but filter across slices at different precisions.
        EXPECT_LE(maxDifference(high, compatibility), 0.004 * maxAbs(high)) << distance;
    }
}

TEST_F(FrameGraphSkyTest, SurfacesReceiveTheSunlightTheAtmosphereTransmits) {
    const Eigen::Vector3d camera(0.0, 2.0, 0.0);
    const FrameView view = lookingAlong(camera, -Eigen::Vector3f::UnitZ());
    // The wall faces +z, so the sun behind the camera lights it at every elevation below.
    const auto lit = [&](SkyKind sky, f32 elevation) {
        scene_ = RenderScene();
        addWall(camera, 10.0, lit_);
        compileSky(sky);
        return texel(renderHdr(view, sunAt(elevation, Eigen::Vector3f::UnitZ())), center, center);
    };
    const FrameSky sky;
    for (const f32 elevation : {60.0F, 3.0F}) {
        const Color unattenuated = lit(SkyKind::None, elevation);
        const Color attenuated = lit(SkyKind::Atmosphere, elevation);
        const Eigen::Vector3f transmittance =
            sky.atmosphere.transmittanceToTop(2.0e-3, std::sin(utils::radians(elevation))).cast<f32>();
        // 10 m of air in front of the wall changes it by far less than the tolerance.
        expectNear(attenuated, unattenuated.cwiseProduct(transmittance), 5e-3F,
                   "elevation " + std::to_string(elevation));
    }
    const Color night = lit(SkyKind::Atmosphere, -10.0F);
    EXPECT_LT(night.maxCoeff(), 1e-4F) << night.transpose();
    EXPECT_GT(lit(SkyKind::None, -10.0F).minCoeff(), 0.05F);
}

TEST_F(FrameGraphSkyTest, SurfacesSeenFromOrbitReceiveTheSunlightReachingTheGround) {
    // 2000 km up, with no air between the camera and the wall in front of it.
    const Eigen::Vector3d camera(0.0, 2.0e6, 0.0);
    const FrameView view = lookingAlong(camera, -Eigen::Vector3f::UnitZ());
    const auto lit = [&](SkyKind sky) {
        scene_ = RenderScene();
        addWall(camera, 10.0, lit_);
        compileSky(sky);
        return texel(renderHdr(view, sunAt(30.0F, Eigen::Vector3f::UnitZ())), center, center);
    };
    const FrameSky sky;
    const Eigen::Vector3f ground = sky.atmosphere.transmittanceToTop(0.0, std::sin(utils::radians(30.0F))).cast<f32>();
    expectNear(lit(SkyKind::Atmosphere), lit(SkyKind::None).cwiseProduct(ground), 5e-3F, "orbit");
}

TEST_F(FrameGraphSkyTest, PlanetCenteredCoordinatesRenderLikeTheLocalFrame) {
    const auto image = [&](const Eigen::Vector3d &planet_center, const Eigen::Vector3d &camera) {
        scene_ = RenderScene();
        addFloor(camera + Eigen::Vector3d(30.0, 0.0, -200.0), lit_);
        compileSky(SkyKind::Atmosphere);
        FrameLighting lighting = sunAt(20, Eigen::Vector3f(1.0F, 0.0F, 1.0F));
        lighting.sky.planet_center = planet_center;
        return renderHdr(lookingAlong(camera, Eigen::Vector3f(0.0F, 0.2F, -1.0F)), lighting);
    };
    const FrameSky sky;
    const Image local = image(sky.planet_center, {0.0, 2.0, 0.0});
    // The same place in a frame centered on the planet, where world coordinates in f32 would be off by up to 0.25 m.
    const Image centered = image(Eigen::Vector3d::Zero(), {0.0, (sky.atmosphere.bottom_radius * 1.0e3) + 2.0, 0.0});
    EXPECT_LE(maxDifference(local, centered), 1.0 / 255.0);
}

TEST_F(FrameGraphSkyTest, TimingsAndTelemetryCoverTheSkyPasses) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    compileSky(SkyKind::Atmosphere);
    const FrameView view = lookingAlong({0.0, 2.0, 0.0}, -Eigen::Vector3f::UnitZ());
    for (usize frame = 0; frame <= FrameGraph::frames_in_flight; ++frame) {
        auto rendered = frame_->render(view, sunAt(30), {}, display_);
        ASSERT_TRUE(rendered) << rendered.unwrap_err();
    }
    auto finished = frame_->finish();
    ASSERT_TRUE(finished) << finished.unwrap_err();
    const FrameTelemetry telemetry = frame_->telemetry();
    ASSERT_TRUE(telemetry.graph.timings);
    expectSpans(*telemetry.graph.timings, afterCull(aroundPost({{"transmittance"},
                                                                {"multi_scattering"},
                                                                {"sky_view"},
                                                                {"aerial_perspective"},
                                                                {"shadow"},
                                                                {"depth"},
                                                                {"forward"},
                                                                {"sky"},
                                                                {"translucent"}},
                                                               {{"display"}})));
    // Sun and atmosphere changes are values: no pipeline is rebuilt.
    const u64 pipeline_builds = telemetry.scene.pipeline_builds;
    FrameLighting changed = sunAt(5);
    changed.sky.atmosphere.rayleigh_scattering *= 2.0;
    (void)renderHdr(view, changed);
    expectStableStructure(pipeline_builds);
}

TEST_F(FrameGraphSkyTest, AtmosphereFramesRejectUnphysicalSkies) {
    compileSky(SkyKind::Atmosphere);
    FrameLighting lighting = sunAt(30);
    lighting.sky.atmosphere.top_radius = lighting.sky.atmosphere.bottom_radius;
    auto rendered = frame_->render(cameraView(), lighting, {}, display_);
    ASSERT_FALSE(rendered);
    EXPECT_NE(rendered.unwrap_err().find("radi"), std::string::npos) << rendered.unwrap_err();
    lighting = sunAt(30);
    lighting.sky.sun_angular_radius = 0.0;
    rendered = frame_->render(cameraView(), lighting, {}, display_);
    ASSERT_FALSE(rendered);
    EXPECT_NE(rendered.unwrap_err().find("sun"), std::string::npos) << rendered.unwrap_err();
}

/// The displayed image of walls that fill the view. At the fixed EV100 -log2(1.2) the exposure scale is exactly 1, so
/// the display shows AgX of the HDR color.
class FrameGraphPostTest : public FrameGraphTest {
protected:
    static constexpr f32 unit_exposure_ev100 = -0.263034406F;

    static FramePost fixedAt(f32 ev100) {
        FramePost post;
        post.exposure.mode = ExposureMode::Fixed;
        post.exposure.fixed_ev100 = ev100;
        return post;
    }

    MaterialInstanceHandle grey(f32 luminance) { return unlitColor({luminance, luminance, luminance, 1.0F}); }

    Image display(const FramePost &post) { return renderDisplay(cameraView(), ambient(), post); }

    static std::array<f64, 4> meanChannels(const Image &pixels) {
        std::array<f64, 4> sums{0.0, 0.0, 0.0, 0.0};
        const usize count = pixels.pixelCount();
        for (usize i = 0; i < count; ++i) {
            for (u32 c = 0; c < pixels.channels(); ++c) {
                sums[c] += pixels.dataU8()[(i * pixels.channels()) + c];
            }
        }
        for (f64 &sum : sums) {
            sum /= static_cast<f64>(std::max<usize>(count, 1));
        }
        return sums;
    }

    /// The displayed red channel averaged over the image, which averages the dither out.
    static f64 meanRed(const Image &pixels) { return meanChannels(pixels)[0]; }

    static int red(const Image &pixels, u32 row, u32 column) { return pixels.atU8<4>(row, column)[0]; }
};

TEST_F(FrameGraphPostTest, AgXShowsMiddleGreyAtHalfDitheredByLessThanAStep) {
    addWall(Eigen::Vector3d::Zero(), 10.0, grey(0.18F));
    compile();
    const Image pixels = display(fixedAt(unit_exposure_ev100));
    // Wrensch's fit maps 0.18 to 0.498, 126.9 of 255; half a step of dither either way rounds it to 126 or 127.
    std::map<int, int> counts;
    for (u32 row = 0; row < pixels.height(); ++row) {
        for (u32 column = 0; column < pixels.width(); ++column) {
            const auto pixel = pixels.atU8<4>(row, column);
            ++counts[pixel[0]];
            EXPECT_LE(std::abs(static_cast<int>(pixel[0]) - static_cast<int>(pixel[1])), 1) << row << "," << column;
            EXPECT_LE(std::abs(static_cast<int>(pixel[0]) - static_cast<int>(pixel[2])), 1) << row << "," << column;
            EXPECT_EQ(pixel[3], 255) << row << "," << column;
        }
    }
    EXPECT_EQ(counts.size(), 2U);
    EXPECT_GT(counts[126], 0);
    EXPECT_GT(counts[127], 0);
}

TEST_F(FrameGraphPostTest, AgXRisesMonotonicallyFromBlackToWhite) {
    const RenderProxyHandle wall = addWall(Eigen::Vector3d::Zero(), 10.0, grey(0.0F));
    compile();
    const FramePost post = fixedAt(unit_exposure_ev100);
    EXPECT_EQ(meanRed(display(post)), 0.0);
    f64 previous = 0.0;
    // AgX clamps to black below 2^-12.47; 2^-10 already shows about 4 of 255.
    for (int stops = -10; stops <= 6; stops += 2) {
        ASSERT_TRUE(scene_.setSectionMaterial(wall, 0, grey(std::ldexp(1.0F, stops))));
        const f64 shown = meanRed(display(post));
        EXPECT_GT(shown, previous) << stops;
        previous = shown;
    }
    // 64 lies past AgX's 4.03 EV above middle grey, where the curve tops out just below 1.
    EXPECT_GE(previous, 254.0);
}

TEST_F(FrameGraphPostTest, TheLookRaisesTheToneCurveToItsContrastAndScalesItsChroma) {
    const RenderProxyHandle wall = addWall(Eigen::Vector3d::Zero(), 10.0, grey(0.18F));
    compile();
    FramePost post = fixedAt(unit_exposure_ev100);
    // AgX shows middle grey at 0.498, and its outset keeps greys grey.
    post.contrast = 2.0F;
    EXPECT_NEAR(meanRed(display(post)), 255.0 * 0.498 * 0.498, 1.5);

    post.contrast = 1.0F;
    ASSERT_TRUE(scene_.setSectionMaterial(wall, 0, unlitColor({0.5F, 0.1F, 0.05F, 1.0F})));
    const auto vivid = meanChannels(display(post));
    post.saturation = 0.0F;
    const auto grey_out = meanChannels(display(post));
    EXPECT_NEAR(grey_out[2], grey_out[0], 1.0);
    EXPECT_NEAR(grey_out[1], grey_out[0], 1.0);
    post.saturation = 1.5F;
    const auto richer = meanChannels(display(post));
    // RGBA: more red than before and less blue.
    EXPECT_GT(richer[0] - richer[2], 1.2 * (vivid[0] - vivid[2]));
}

TEST_F(FrameGraphPostTest, FixedExposureScalesTheSceneByWholeStops) {
    const RenderProxyHandle wall = addWall(Eigen::Vector3d::Zero(), 10.0, grey(0.18F));
    compile();
    const Image at_two = display(fixedAt(2.0F));
    FramePost compensated = fixedAt(3.0F);
    compensated.exposure.compensation = 1.0F;
    EXPECT_EQ(maxDifference(display(compensated), at_two), 0.0);
    const Image at_three = display(fixedAt(3.0F));
    EXPECT_LT(meanRed(at_three), meanRed(at_two) - 10.0);
    // Twice the light one stop higher shows the same image.
    ASSERT_TRUE(scene_.setSectionMaterial(wall, 0, grey(0.36F)));
    EXPECT_LE(maxDifference(display(fixedAt(3.0F)), at_two), 1.0);
}

TEST_F(FrameGraphPostTest, CompatibilityTierExposesAtTheFixedEv100InEitherMode) {
    VERNON_REQUIRE_DEVICE(supports_compute);
    addWall(Eigen::Vector3d::Zero(), 10.0, grey(0.18F));
    compile();
    const Image fixed = display(fixedAt(2.0F));
    FramePost automatic = fixedAt(2.0F);
    automatic.exposure.mode = ExposureMode::Auto;
    automatic.delta_seconds = 100.0F;
    // Given that long, the high tier adapts to the grey wall's metered EV100 near 0.5, far from the fixed 2.
    EXPECT_GT(maxDifference(display(automatic), fixed), 10.0);
    compile(FrameTier::Compatibility);
    EXPECT_EQ(maxDifference(display(fixedAt(2.0F)), fixed), 0.0);
    EXPECT_EQ(maxDifference(display(automatic), fixed), 0.0);
}

TEST_F(FrameGraphPostTest, AutoExposureMetersTheSceneAtOnceThenAdaptsOverTime) {
    VERNON_REQUIRE_DEVICE(supports_compute);
    // Luminances at histogram bin centers, 2^-0.875 and 2^1.125, meter exactly to EV100 2.125 and 4.125.
    const f32 dim = std::exp2(-0.875F);
    const MaterialInstanceHandle dim_grey = grey(dim);
    const MaterialInstanceHandle bright_grey = grey(4.0F * dim);
    const RenderProxyHandle wall = addWall(Eigen::Vector3d::Zero(), 10.0, dim_grey);
    compile();
    FramePost automatic;
    automatic.exposure.speed_up = 1.0F;
    automatic.exposure.speed_down = 2.0F;
    const auto expectExposedAt = [&](f32 delta_seconds, f32 ev100) {
        SCOPED_TRACE("EV100 " + std::to_string(ev100));
        automatic.delta_seconds = delta_seconds;
        const Image metered = display(automatic);
        // The Fixed frame leaves the adapted EV100 where the Auto frame took it.
        EXPECT_LE(maxDifference(metered, display(fixedAt(ev100))), 1.0);
    };
    // The first frame takes the metered exposure however long it lasted.
    expectExposedAt(1.0F, 2.125F);
    ASSERT_TRUE(scene_.setSectionMaterial(wall, 0, bright_grey));
    // Two stops brighter, adapting for ln 2 seconds at 1/s covers half of them; no time covers none.
    expectExposedAt(std::log(2.0F), 3.125F);
    expectExposedAt(0.0F, 3.125F);
    ASSERT_TRUE(scene_.setSectionMaterial(wall, 0, dim_grey));
    // Darkening adapts at 2/s.
    expectExposedAt(0.5F * std::log(2.0F), 2.625F);
    expectExposedAt(100.0F, 2.125F);
}

TEST_F(FrameGraphPostTest, BloomKeepsUniformScenesAndSpreadsBrightLight) {
    const RenderProxyHandle wall = addWall(Eigen::Vector3d::Zero(), 10.0, grey(0.18F));
    compile();
    FramePost post = fixedAt(unit_exposure_ev100);
    post.bloom_intensity = 0.0F;
    const Image sharp = display(post);
    post.bloom_intensity = 1.0F;
    // Every level of a uniform scene holds its color, so their mean is the scene itself.
    EXPECT_LE(maxDifference(display(post), sharp), 1.0);

    // A small sphere 4 stops past AgX's white on black; the bloom must spread it evenly in every direction.
    ASSERT_TRUE(scene_.remove(wall));
    addSphere({0.0, 0.0, -30.0}, grey(256.0F));
    post.bloom_intensity = 0.0F;
    EXPECT_EQ(red(display(post), size / 2, (size / 2) + 8), 0);
    post.bloom_intensity = 0.04F;
    const Image glowing = display(post);
    constexpr int center = size / 2;
    const auto around = [&](int distance) {
        const std::array<int, 4> taps{
            red(glowing, center, center + distance), red(glowing, center, center - 1 - distance),
            red(glowing, center + distance, center), red(glowing, center - 1 - distance, center)};
        EXPECT_LE(*std::max_element(taps.begin(), taps.end()) - *std::min_element(taps.begin(), taps.end()), 2)
            << distance;
        return taps[0];
    };
    const int near = around(4);
    const int middle = around(8);
    const int far = around(16);
    EXPECT_GT(near, middle);
    EXPECT_GT(middle, far);
    EXPECT_GT(far, 0);
}

TEST_F(FrameGraphPostTest, ResizedFramesPostProcessLikeFreshlyCompiledOnes) {
    addSphere({0.0, 0.0, -30.0}, grey(256.0F));
    compile();
    const FramePost post = fixedAt(unit_exposure_ev100);
    (void)display(post);
    ASSERT_TRUE(frame_->resize({size / 2, size / 2}));
    const Image resized = display(post);
    auto compiled = FrameGraph::compile({{size / 2, size / 2}}, scene_, geometry_, materials_);
    ASSERT_TRUE(compiled) << compiled.unwrap_err();
    frame_ = std::move(compiled).unwrap();
    EXPECT_EQ(maxDifference(display(post), resized), 0.0);
}

TEST_F(FrameGraphPostTest, TemporalAntialiasingLeavesAUniformImageAsItIs) {
    addWall(Eigen::Vector3d::Zero(), 10.0, grey(0.18F));
    compile();
    const FramePost post = fixedAt(unit_exposure_ev100);
    const Image aliased = display(post);
    compile(none, Antialiasing::Temporal);
    Image resolved;
    for (u64 frame = 0; frame < PostPasses::jitter_period * 2; ++frame) {
        resolved = display(post);
    }
    // The resolve rounds through RGBA16Float once more, which may move a dithered value by a step.
    EXPECT_LE(maxDifference(resolved, aliased), 1.0);
}

TEST_F(FrameGraphPostTest, TemporalAntialiasingBlendsAnEdgeWithWhatLiesBehindIt) {
    addSphere({0.0, 0.0, -5.0}, grey(0.18F));
    const FramePost post = fixedAt(unit_exposure_ev100);
    // Neither the background nor the sphere, which shows at about 127, nor dither away from either.
    const auto blended = [](const Image &pixels) {
        int count = 0;
        for (u32 row = 0; row < pixels.height(); ++row) {
            for (u32 column = 0; column < pixels.width(); ++column) {
                const int shown = red(pixels, row, column);
                count += shown > 8 && shown < 119 ? 1 : 0;
            }
        }
        return count;
    };
    compile();
    const int aliased = blended(display(post));
    compile(none, Antialiasing::Temporal);
    Image resolved;
    for (u64 frame = 0; frame < PostPasses::jitter_period * 2; ++frame) {
        resolved = display(post);
    }
    // The sphere is about 25 pixels across, so its outline crosses about 80 pixels.
    EXPECT_GE(blended(resolved), aliased + 30) << aliased;
    // A still camera reprojects every texel onto itself, so the history only averages the jittered samples, which lie
    // within the pixel: the outline blends about a pixel wide. History moved by each frame's jitter blends about 130.
    EXPECT_LE(blended(resolved), aliased + 90) << aliased;
}

TEST_F(FrameGraphPostTest, SharpeningRaisesTheContrastAcrossAResolvedEdge) {
    addSphere({0.0, 0.0, -5.0}, grey(0.18F));
    compile(none, Antialiasing::Temporal);
    // The sum of the red steps between horizontal neighbors, which sharpening raises across an edge.
    const auto contrast = [](const Image &pixels) {
        f64 sum = 0.0;
        for (u32 row = 0; row < pixels.height(); ++row) {
            for (u32 column = 1; column < pixels.width(); ++column) {
                sum += std::abs(red(pixels, row, column) - red(pixels, row, column - 1));
            }
        }
        return sum;
    };
    const auto resolved = [&](f32 sharpness) {
        FramePost post = fixedAt(unit_exposure_ev100);
        post.sharpness = sharpness;
        Image pixels;
        for (u64 frame = 0; frame < PostPasses::jitter_period * 2; ++frame) {
            pixels = display(post);
        }
        return pixels;
    };
    const f64 soft = contrast(resolved(0.0F));
    EXPECT_GT(contrast(resolved(1.0F)), soft * 1.05) << soft;
}

TEST(PostPassesTest, TheJitterStaysWithinThePixelAndRepeatsEveryPeriod) {
    const std::array<u32, 2> extent{64, 32};
    std::set<std::pair<f32, f32>> seen;
    for (u64 frame = 0; frame < PostPasses::jitter_period; ++frame) {
        const Eigen::Vector2f jitter = PostPasses::jitter(frame, extent);
        // Half a pixel either way is 1 / extent in normalized device units, which span 2 across the image.
        EXPECT_LT(std::abs(jitter.x()), 1.0F / static_cast<f32>(extent[0])) << frame;
        EXPECT_LT(std::abs(jitter.y()), 1.0F / static_cast<f32>(extent[1])) << frame;
        EXPECT_EQ(PostPasses::jitter(frame + PostPasses::jitter_period, extent), jitter) << frame;
        seen.insert({jitter.x(), jitter.y()});
    }
    EXPECT_EQ(seen.size(), PostPasses::jitter_period);
}

TEST_F(FrameGraphPostTest, RejectsPostSettingsOutsideTheirDomains) {
    compile();
    const std::array<std::pair<std::function<void(FramePost &)>, const char *>, 9> cases{{
        {[](FramePost &post) { post.exposure.low_fraction = 0.9F; }, "fractions"},
        {[](FramePost &post) { post.exposure.high_fraction = 1.5F; }, "fractions"},
        {[](FramePost &post) { post.exposure.min_ev100 = 30.0F; }, "min_ev100"},
        {[](FramePost &post) { post.exposure.speed_down = 0.0F; }, "speeds"},
        {[](FramePost &post) { post.delta_seconds = -1.0F; }, "delta seconds"},
        {[](FramePost &post) { post.exposure.compensation = std::numeric_limits<f32>::infinity(); }, "finite"},
        {[](FramePost &post) { post.bloom_intensity = 2.0F; }, "bloom intensity"},
        {[](FramePost &post) { post.contrast = 0.0F; }, "contrast"},
        {[](FramePost &post) { post.sharpness = -0.5F; }, "sharpness"},
    }};
    for (const auto &[mutate, expected] : cases) {
        FramePost post;
        mutate(post);
        auto rendered = frame_->render(cameraView(), ambient(), post, display_);
        ASSERT_FALSE(rendered) << expected;
        EXPECT_NE(rendered.unwrap_err().find(expected), std::string::npos) << rendered.unwrap_err();
    }
    auto finished = frame_->finish();
    EXPECT_TRUE(finished) << finished.unwrap_err();
}

/// Copies the HDR color into the display target over what the display transform wrote, as an editor overlay would.
class ResolveOverlay final : public FrameFeature {
public:
    Result<Unit, std::string> setup(RenderGraphBuilder &builder, const FrameTargets &targets) override {
        builder.addPass({"overlay", FrameStage::Overlay, "pipelines/display_resolve", none, GraphPassKind::Bound, 3})
            .texture("sceneColor", targets.hdr_color)
            .color({0, targets.display, program::ProgramAttachmentLoadOperation::Preserve});
        return Ok(unit);
    }

    Result<Unit, std::string> prepare(RenderGraph & /*graph*/, const FrameInputs & /*inputs*/) override {
        return Ok(unit);
    }
};

/// Writes a transmittance LUT of its own in the first stage, although it is added after every built-in pass.
class PrecomputeProbe final : public FrameFeature {
public:
    Result<Unit, std::string> setup(RenderGraphBuilder &builder, const FrameTargets & /*targets*/) override {
        const GraphTexture lut =
            builder.createTexture({"probe_lut", TextureDimension::Texture2D, TextureFormat::RGBA16Float,
                                   std::array<u32, 3>{transmittance_lut_extent[0], transmittance_lut_extent[1], 1},
                                   TextureLifetime::Frame, true});
        builder.addPass(fullscreenPass("probe", FrameStage::Precompute, "pipelines/sky/transmittance"))
            .value("medium")
            .color({0, lut, program::ProgramAttachmentLoadOperation::Discard});
        return Ok(unit);
    }

    Result<Unit, std::string> prepare(RenderGraph & /*graph*/, const FrameInputs & /*inputs*/) override {
        return Ok(unit);
    }
};

/// Declares no passes but needs compute, as a feature with a compute pass does.
class ComputeFeature final : public FrameFeature {
public:
    FrameCapabilities requirements() const override { return {true, false}; }

    Result<Unit, std::string> setup(RenderGraphBuilder & /*builder*/, const FrameTargets & /*targets*/) override {
        return Ok(unit);
    }

    Result<Unit, std::string> prepare(RenderGraph & /*graph*/, const FrameInputs & /*inputs*/) override {
        return Ok(unit);
    }
};

class FrameGraphExtensionTest : public FrameGraphTest {
protected:
    void compileWith(std::vector<std::shared_ptr<FrameFeature>> extensions, Option<FrameTier> tier = none) {
        FrameSettings settings{{size, size}};
        settings.tier = tier;
        settings.extensions = std::move(extensions);
        auto compiled = FrameGraph::compile(settings, scene_, geometry_, materials_);
        ASSERT_TRUE(compiled) << compiled.unwrap_err();
        frame_ = std::move(compiled).unwrap();
    }
};

TEST_F(FrameGraphExtensionTest, OverlayPassDrawsOverTheDisplayTarget) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    addSphere({0.0, 0.0, -5.0}, unlit_);
    compileWith({std::make_shared<ResolveOverlay>()});
    const Image shown = renderDisplay(cameraView(), ambient(), {});
    auto hdr = captureFloatTexels(frame_->hdrColor());
    ASSERT_TRUE(hdr) << hdr.unwrap_err();
    const Image &hdr_image = hdr.unwrap();
    Image resolved = Image::createU8(hdr_image.width(), hdr_image.height(), 4);
    for (usize i = 0; i < hdr_image.pixelCount(); ++i) {
        for (u32 c = 0; c < 3; ++c) {
            const f32 scaled = std::clamp(hdr_image.dataF32()[(i * 4) + c] * 255.0F, 0.0F, 255.0F);
            resolved.dataU8()[(i * 4) + c] = static_cast<u8>(std::lround(scaled));
        }
        // The resolve writes opaque alpha whatever the scene's.
        resolved.dataU8()[(i * 4) + 3] = 255;
    }
    // Without the overlay the display shows the exposed AgX image, far from the scene's own color.
    EXPECT_LE(maxDifference(shown, resolved), 1.0);
    const Option<FrameTimings> timings = frame_->telemetry().graph.timings;
    ASSERT_TRUE(timings);
    expectSpans(*timings, afterCull(aroundPost({{"shadow"}, {"depth"}, {"forward"}, {"translucent"}},
                                               {{"display"}, {"overlay"}})));
}

TEST_F(FrameGraphExtensionTest, PassesOfAnEarlierStageRunFirstWhateverTheOrderTheyWereAdded) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    compileWith({std::make_shared<PrecomputeProbe>()});
    renderAndFinish(cameraView(), ambient(), {});
    const Option<FrameTimings> timings = frame_->telemetry().graph.timings;
    ASSERT_TRUE(timings);
    expectSpans(*timings,
                afterCull(aroundPost({{"probe"}, {"shadow"}, {"depth"}, {"forward"}, {"translucent"}}, {{"display"}})));
}

TEST_F(FrameGraphExtensionTest, AFeatureServesOneFrameGraphAtATime) {
    const auto overlay = std::make_shared<ResolveOverlay>();
    compileWith({overlay});
    FrameSettings settings{{size, size}};
    settings.extensions = {overlay};
    auto second = FrameGraph::compile(settings, scene_, geometry_, materials_);
    ASSERT_FALSE(second);
    EXPECT_NE(second.unwrap_err().find("one frame graph at a time"), std::string::npos) << second.unwrap_err();
    frame_.reset();
    compileWith({overlay});
}

TEST_F(FrameGraphExtensionTest, TheTierFollowsTheDeviceUnlessForced) {
    const bool capable = test::testDeviceCapabilities().supports_compute != 0;
    ASSERT_NO_FATAL_FAILURE(compileWith({}));
    EXPECT_EQ(frame_->tier(), capable ? FrameTier::High : FrameTier::Compatibility);
    ASSERT_NO_FATAL_FAILURE(compileWith({}, FrameTier::Compatibility));
    EXPECT_EQ(frame_->tier(), FrameTier::Compatibility);
    if (!capable) {
        FrameSettings settings{{size, size}};
        settings.tier = FrameTier::High;
        auto rejected = FrameGraph::compile(settings, scene_, geometry_, materials_);
        ASSERT_FALSE(rejected);
        EXPECT_NE(rejected.unwrap_err().find("the high tier needs compute, storage buffers, which the device lacks"),
                  std::string::npos)
            << rejected.unwrap_err();
    }
}

TEST_F(FrameGraphExtensionTest, TheDeviceStaysWithinTheTestDevicesVersion) {
    const Option<backend::ApiVersion> &max_version = backend::devicePreference().max_version;
    if (!max_version) {
        GTEST_SKIP() << "the test device takes the newest version";
    }
    const VernonRuntimeCapabilities capabilities = test::testDeviceCapabilities();
    const backend::ApiVersion version{capabilities.api_version_major, capabilities.api_version_minor};
    if (!(version <= *max_version) && backend::devicePreference().backend == backend::DeviceBackend::OpenGL) {
        // Mesa (llvmpipe, WSL's d3d12) answers a core profile request with its newest core version, which the GL spec
        // allows, so no context it creates stays within the cap.
        const auto *gl_version = reinterpret_cast<const char *>(glGetString(GL_VERSION));
        if (gl_version != nullptr && std::string_view(gl_version).find("Mesa") != std::string_view::npos) {
            GTEST_SKIP() << "Mesa creates its newest core version whatever version is asked for: " << gl_version;
        }
    }
    EXPECT_TRUE((version <= *max_version)) << capabilities.api_version_major << "." << capabilities.api_version_minor;
}

TEST_F(FrameGraphExtensionTest, AFeatureNeedingWhatItsTierLacksIsRejected) {
    FrameSettings settings{{size, size}};
    settings.tier = FrameTier::Compatibility;
    settings.extensions = {std::make_shared<ComputeFeature>()};
    auto rejected = FrameGraph::compile(settings, scene_, geometry_, materials_);
    ASSERT_FALSE(rejected);
    // The scene and post features come first.
    EXPECT_NE(rejected.unwrap_err().find("frame feature 2 needs compute, which the compatibility tier lacks"),
              std::string::npos)
        << rejected.unwrap_err();
    ASSERT_NO_FATAL_FAILURE(compileWith({std::make_shared<ResolveOverlay>()}, FrameTier::Compatibility));
    EXPECT_EQ(frame_->tier(), FrameTier::Compatibility);
    renderAndFinish(cameraView(), ambient(), {});
}

TEST_F(FrameGraphExtensionTest, SelectionOutlineSurroundsTheVisiblePartOfSelectedProxies) {
    addFloor({0.0, 0.0, -20.0}, lit_);
    const RenderProxyHandle sphere = addSphere({0.0, 0.0, -5.0}, unlit_);
    constexpr ProxyFlags selectable = ProxyFlags::Visible | ProxyFlags::Selectable;
    ASSERT_TRUE(scene_.setFlags(sphere, selectable | ProxyFlags::Selected));
    FramePost post;
    post.exposure.mode = ExposureMode::Fixed;
    compile();
    const Image plain = renderDisplay(cameraView(), ambient(), post);

    constexpr OutlineStyle style{{1.0F, 0.0F, 1.0F, 1.0F}, 2};
    const auto outline = std::make_shared<SelectionOutline>(style);
    frame_.reset();
    compileWith({outline});
    const Image outlined = renderDisplay(cameraView(), ambient(), post);
    const std::vector<u32> ids = objectIds();
    EXPECT_EQ(idAt(ids, size / 2, size / 2),
              (scene_.find(sphere).unwrap().get().pick_ids[0] + 1) | selected_object_bit);
    const auto selected = [&](int row, int column) {
        return row >= 0 && row < static_cast<int>(size) && column >= 0 && column < static_cast<int>(size) &&
               (idAt(ids, row, column) & selected_object_bit) != 0;
    };
    Image expected = plain;
    usize outline_pixels = 0;
    const auto radius = static_cast<int>(style.width);
    for (int row = 0; row < static_cast<int>(size); ++row) {
        for (int column = 0; column < static_cast<int>(size); ++column) {
            bool near = false;
            for (int dy = -radius; dy <= radius; ++dy) {
                for (int dx = -radius; dx <= radius; ++dx) {
                    near = near || ((dx * dx) + (dy * dy) <= radius * radius && selected(row + dy, column + dx));
                }
            }
            if (!selected(row, column) && near) {
                const u8 alpha = expected.atU8<4>(static_cast<u32>(row), static_cast<u32>(column))[3];
                expected.setU8<4>(static_cast<u32>(row), static_cast<u32>(column), {255, 0, 255, alpha});
                ++outline_pixels;
            }
        }
    }
    EXPECT_GT(outline_pixels, 0U);
    EXPECT_EQ(maxDifference(outlined, expected), 0.0);

    ASSERT_TRUE(scene_.setFlags(sphere, selectable));
    EXPECT_EQ(maxDifference(renderDisplay(cameraView(), ambient(), post), plain), 0.0);
}

TEST_F(FrameGraphExtensionTest, SelectionOutlineRejectsAStyleOutOfRange) {
    const auto outline = std::make_shared<SelectionOutline>();
    compileWith({outline});
    for (const OutlineStyle style : {OutlineStyle{{1.0F, 0.0F, 1.0F, 1.0F}, 0},
                                     OutlineStyle{{1.0F, 0.0F, 1.0F, 1.0F}, OutlineStyle::max_width + 1},
                                     OutlineStyle{{1.5F, 0.0F, 1.0F, 1.0F}, 2}}) {
        outline->setStyle(style);
        auto rendered = frame_->render(cameraView(), ambient(), {}, display_);
        ASSERT_FALSE(rendered);
        EXPECT_NE(rendered.unwrap_err().find("outline"), std::string::npos) << rendered.unwrap_err();
    }
    outline->setStyle({});
    renderAndFinish(cameraView(), ambient(), {});
}

class FrameGraphDebugDrawTest : public FrameGraphExtensionTest {
protected:
    static constexpr DebugColor red{1.0F, 0.0F, 0.0F, 1.0F};

    void SetUp() override {
        FrameGraphExtensionTest::SetUp();
        post_.exposure.mode = ExposureMode::Fixed;
        compileWith({debug_});
        plain_ = display();
    }

    Image display() { return renderDisplay(cameraView(), ambient(), post_); }

    /// The pixels where `shown` differs from the frame without lines; each must be exactly `red`.
    std::vector<std::array<int, 2>> linePixels(const Image &shown) const {
        std::vector<std::array<int, 2>> pixels;
        for (u32 row = 0; row < shown.height(); ++row) {
            for (u32 column = 0; column < shown.width(); ++column) {
                const auto pixel = shown.atU8<4>(row, column);
                const auto base = plain_.atU8<4>(row, column);
                if (pixel != base) {
                    EXPECT_EQ(pixel, (std::array<u8, 4>{255, 0, 0, base[3]})) << row << "," << column;
                    pixels.push_back({static_cast<int>(row), static_cast<int>(column)});
                }
            }
        }
        return pixels;
    }

    std::shared_ptr<DebugDraw> debug_ = std::make_shared<DebugDraw>();
    FramePost post_;
    Image plain_;
};

TEST_F(FrameGraphDebugDrawTest, TestedLinesHideBehindTheSceneAndOthersDrawOverIt) {
    const RenderProxyHandle sphere = addSphere({0.0, 0.0, -5.0}, unlit_);
    ASSERT_TRUE(scene_.setFlags(sphere, ProxyFlags::Visible | ProxyFlags::Selectable));
    plain_ = display();
    const std::vector<u32> ids = objectIds();
    const auto onSphere = [&](const std::vector<std::array<int, 2>> &pixels) {
        return std::count_if(pixels.begin(), pixels.end(), [&](const std::array<int, 2> &pixel) {
            return idAt(ids, pixel[0], pixel[1]) == sphere.index + 1;
        });
    };
    const Eigen::Vector3d from{-10.0, 0.0, -10.0};
    const Eigen::Vector3d to{10.0, 0.0, -10.0};

    debug_->line(from, to, red);
    const std::vector<std::array<int, 2>> tested = linePixels(display());
    EXPECT_GE(tested.size(), size / 2);
    EXPECT_EQ(onSphere(tested), 0);

    debug_->line(from, to, red, DebugDepth::AlwaysVisible);
    const std::vector<std::array<int, 2>> visible = linePixels(display());
    EXPECT_GT(onSphere(visible), 0);
    EXPECT_GT(visible.size(), tested.size());

    // Immediate: a frame without new lines draws none.
    EXPECT_EQ(maxDifference(display(), plain_), 0.0);
    EXPECT_EQ(passTelemetry("debug_lines").draws, 0U);
}

TEST_F(FrameGraphDebugDrawTest, BoxesAreTheTransformedBoundsEdges) {
    ProxyTransform transform;
    transform.translation = {0.0, 0.0, -5.0};
    transform.rotation = Eigen::Quaternionf(Eigen::AngleAxisf(utils::radians(90.0F), Eigen::Vector3f::UnitZ()));
    transform.scale = {0.5F, 1.0F, 1.0F};
    // Scaled first, the 4 x 2 x 2 bounds become a 2 x 2 x 2 cube whatever the quarter turn about the view axis; rotated
    // first, they would become 1 x 4 x 2. The cube's front face is at depth 4.
    debug_->box(geometry::AxisAlignedBound3f(Eigen::Vector3f(-2.0F, -1.0F, -1.0F), Eigen::Vector3f(2.0F, 1.0F, 1.0F)),
                transform, red, DebugDepth::AlwaysVisible);
    EXPECT_EQ(debug_->pendingLines(), 12U);
    const std::vector<std::array<int, 2>> pixels = linePixels(display());
    EXPECT_EQ(debug_->pendingLines(), 0U);
    EXPECT_EQ(passTelemetry("debug_lines").draws, 1U);
    const Eigen::Vector4f corner = cameraView().viewProjection() * Eigen::Vector4f(1.0F, 1.0F, -4.0F, 1.0F);
    const f32 half = corner.x() / corner.w() * static_cast<f32>(size) / 2.0F;
    const f32 center = static_cast<f32>(size) / 2.0F;
    ASSERT_FALSE(pixels.empty());
    bool on_front_edge = false;
    for (const auto &[row, column] : pixels) {
        const f32 x = static_cast<f32>(column) + 0.5F - center;
        const f32 y = static_cast<f32>(row) + 0.5F - center;
        EXPECT_LE(std::max(std::abs(x), std::abs(y)), half + 1.0F) << row << "," << column;
        on_front_edge = on_front_edge || (std::abs(std::abs(x) - half) <= 1.0F && std::abs(y) < half - 1.0F);
    }
    EXPECT_TRUE(on_front_edge);
}

TEST_F(FrameGraphDebugDrawTest, SpheresAreThreeCircles) {
    debug_->sphere({0.0, 0.0, -5.0}, 1.0, red, DebugDepth::Tested, 16);
    EXPECT_EQ(debug_->pendingLines(), 48U);
    EXPECT_FALSE(linePixels(display()).empty());
    EXPECT_EQ(debug_->pendingLines(), 0U);
}

TEST_F(FrameGraphDebugDrawTest, RejectsNonFiniteEndsAndColorsOutOfRange) {
    debug_->line({0.0, 0.0, -5.0}, {std::nan(""), 0.0, -5.0}, red);
    auto rendered = frame_->render(cameraView(), ambient(), post_, display_);
    ASSERT_FALSE(rendered);
    EXPECT_NE(rendered.unwrap_err().find("debug line 0 has a non-finite end"), std::string::npos)
        << rendered.unwrap_err();
    debug_->line({0.0, 0.0, -5.0}, {1.0, 0.0, -5.0}, red);
    debug_->line({0.0, 0.0, -5.0}, {1.0, 0.0, -5.0}, {2.0F, 0.0F, 0.0F, 1.0F});
    rendered = frame_->render(cameraView(), ambient(), post_, display_);
    ASSERT_FALSE(rendered);
    EXPECT_NE(rendered.unwrap_err().find("debug line 1 has a color channel outside [0, 1]"), std::string::npos)
        << rendered.unwrap_err();
    // Rejected lines are consumed with their frame.
    EXPECT_EQ(maxDifference(display(), plain_), 0.0);
}

/// Declarations the render graph must reject, each beside the one change that makes it compile.
class RenderGraphCompileTest : public AppTestEnvironment {
protected:
    static constexpr std::array<u32, 2> frame_extent{32, 32};

    static GraphTexture lut(RenderGraphBuilder &builder, const char *name, std::array<u32, 2> size,
                            bool exported = false) {
        return builder.createTexture({name, TextureDimension::Texture2D, TextureFormat::RGBA16Float,
                                      std::array<u32, 3>{size[0], size[1], 1}, TextureLifetime::Frame, exported});
    }

    static GraphColorAttachment drawn(GraphTexture lut) {
        return {0, lut, program::ProgramAttachmentLoadOperation::Discard};
    }

    static PassBuilder transmittance(RenderGraphBuilder &builder, GraphTexture written) {
        return builder.addPass(fullscreenPass("transmittance", FrameStage::Precompute, "pipelines/sky/transmittance"))
            .value("medium")
            .color(drawn(written));
    }

    static void multiScattering(RenderGraphBuilder &builder, GraphTexture transmittance_lut) {
        builder.addPass(fullscreenPass("multi_scattering", FrameStage::Precompute, "pipelines/sky/multi_scattering"))
            .value("medium")
            .texture("transmittance", transmittance_lut)
            .sampler("lut_sampler", SamplerDescriptor3D{})
            .color(drawn(lut(builder, "multi_scattering", multi_scattering_lut_extent, true)));
    }

    static GraphTexture imported(RenderGraphBuilder &builder, const char *name, TextureFormat format) {
        return builder.importTexture(name, TextureDimension::Texture2D, format);
    }

    /// The display pass, with its other inputs imported so that no pass needs to write them first.
    static PassBuilder display(RenderGraphBuilder &builder, GraphTexture scene_color, GraphTexture target) {
        return builder
            .addPass({"display", FrameStage::Display, "pipelines/post/display", none, GraphPassKind::Bound, 3})
            .value("post")
            .texture("scene_color", scene_color)
            .texture("bloom", imported(builder, "bloom", TextureFormat::RGBA16Float))
            .sampler("linear", SamplerDescriptor3D{})
            .texture("exposure", imported(builder, "exposure", TextureFormat::RGBA16Float))
            .color({0, target, program::ProgramAttachmentLoadOperation::Discard});
    }

    static void expectCompiles(RenderGraphBuilder &&builder) {
        auto compiled = std::move(builder).compile(frame_extent);
        EXPECT_TRUE(compiled) << compiled.unwrap_err();
    }

    static void expectRejected(RenderGraphBuilder &&builder, std::initializer_list<const char *> named) {
        auto compiled = std::move(builder).compile(frame_extent);
        ASSERT_FALSE(compiled);
        for (const char *name : named) {
            EXPECT_NE(compiled.unwrap_err().find(name), std::string::npos) << compiled.unwrap_err();
        }
    }
};

TEST_F(RenderGraphCompileTest, RejectsAFrameTextureReadBeforeAnyPassWritesIt) {
    {
        RenderGraphBuilder builder;
        multiScattering(builder, lut(builder, "transmittance", transmittance_lut_extent));
        expectRejected(std::move(builder),
                       {"pass multi_scattering", "texture transmittance", "before any pass writes it"});
    }
    RenderGraphBuilder builder;
    const GraphTexture written = lut(builder, "transmittance", transmittance_lut_extent);
    multiScattering(builder, written);
    // Added after its reader but in the same stage, so it still runs after it.
    transmittance(builder, written);
    expectRejected(std::move(builder), {"pass multi_scattering", "before any pass writes it"});
    RenderGraphBuilder ordered;
    const GraphTexture first = lut(ordered, "transmittance", transmittance_lut_extent);
    transmittance(ordered, first);
    multiScattering(ordered, first);
    expectCompiles(std::move(ordered));
}

TEST_F(RenderGraphCompileTest, RejectsAFrameTextureNoPassReadsUnlessItIsExported) {
    {
        RenderGraphBuilder builder;
        transmittance(builder, lut(builder, "transmittance", transmittance_lut_extent));
        expectRejected(std::move(builder), {"texture transmittance", "never read"});
    }
    RenderGraphBuilder builder;
    transmittance(builder, lut(builder, "transmittance", transmittance_lut_extent, true));
    expectCompiles(std::move(builder));
}

TEST_F(RenderGraphCompileTest, APersistentFrameRelativeTextureStartsOverAtZeroWhenTheFrameResizes) {
    RenderGraphBuilder builder;
    const GraphTexture state = builder.createTexture({"state", TextureDimension::Texture2D, TextureFormat::RGBA16Float,
                                                      FrameRelative{}, TextureLifetime::Persistent, true});
    const GraphPass pass = transmittance(builder, state).pass();
    auto compiled = std::move(builder).compile(frame_extent);
    ASSERT_TRUE(compiled) << compiled.unwrap_err();
    const std::unique_ptr<RenderGraph> graph = std::move(compiled).unwrap();
    // A medium that scatters and absorbs nothing over Earth's radii; zero radii would put the ground and the top of
    // the atmosphere at the planet's center.
    AtmosphereParameters empty;
    empty.rayleigh_scattering.setZero();
    empty.mie_scattering.setZero();
    empty.mie_extinction.setZero();
    empty.ozone_absorption.setZero();
    auto medium = setStruct(*graph, {pass}, "medium", mediumFields(empty));
    ASSERT_TRUE(medium) << medium.unwrap_err();
    auto invoked = graph->invoke();
    ASSERT_TRUE(invoked) << invoked.unwrap_err();
    auto finished = graph->finish();
    ASSERT_TRUE(finished) << finished.unwrap_err();
    // Through an empty medium the transmittance is 1 everywhere.
    auto written = captureFloatTexels(graph->texture2D(state));
    ASSERT_TRUE(written) << written.unwrap_err();
    const auto maxAbsVal = [](const Image &image) {
        f64 maximum = 0.0;
        for (usize i = 0; i < image.valueCount(); ++i) {
            maximum = std::max(maximum, std::abs(static_cast<f64>(image.dataF32()[i])));
        }
        return maximum;
    };
    EXPECT_GT(maxAbsVal(written.unwrap()), 0.0);

    auto resized = graph->resize({frame_extent[0] / 2, frame_extent[1] / 2});
    ASSERT_TRUE(resized) << resized.unwrap_err();
    auto restarted = captureFloatTexels(graph->texture2D(state));
    ASSERT_TRUE(restarted) << restarted.unwrap_err();
    EXPECT_EQ(restarted.unwrap().width(), frame_extent[0] / 2);
    EXPECT_EQ(maxAbsVal(restarted.unwrap()), 0.0);
}

TEST_F(RenderGraphCompileTest, RejectsUndeclaredParametersAndDeclarationsNamingNone) {
    {
        RenderGraphBuilder builder;
        builder.addPass(fullscreenPass("transmittance", FrameStage::Precompute, "pipelines/sky/transmittance"))
            .color(drawn(lut(builder, "transmittance", transmittance_lut_extent, true)));
        expectRejected(std::move(builder), {"pass transmittance", "'medium'", "does not declare"});
    }
    RenderGraphBuilder builder;
    transmittance(builder, lut(builder, "transmittance", transmittance_lut_extent, true)).value("bogus");
    expectRejected(std::move(builder), {"pass transmittance", "'bogus'", "lacks"});
}

TEST_F(RenderGraphCompileTest, RejectsAPassThatAttachesATextureTwiceOrAlsoBindsIt) {
    {
        RenderGraphBuilder builder;
        const GraphTexture scene = imported(builder, "scene", TextureFormat::RGBA16Float);
        display(builder, scene, scene);
        expectRejected(std::move(builder), {"pass display", "'scene_color'", "texture scene", "also attaches"});
    }
    {
        RenderGraphBuilder builder;
        const GraphTexture target = imported(builder, "target", TextureFormat::RGBA8UNorm);
        display(builder, imported(builder, "scene", TextureFormat::RGBA16Float), target)
            .color({1, target, program::ProgramAttachmentLoadOperation::Discard});
        expectRejected(std::move(builder), {"pass display", "attaches texture target twice"});
    }
    RenderGraphBuilder builder;
    display(builder, imported(builder, "scene", TextureFormat::RGBA16Float),
            imported(builder, "target", TextureFormat::RGBA8UNorm));
    expectCompiles(std::move(builder));
}

TEST_F(RenderGraphCompileTest, RejectsPerDrawGroupsWithoutTheirSeparatorAndVolumeImports) {
    {
        RenderGraphBuilder builder;
        transmittance(builder, lut(builder, "transmittance", transmittance_lut_extent, true)).perDraw("medium");
        expectRejected(std::move(builder), {"pass transmittance", "'medium'", "must end in '.'"});
    }
    RenderGraphBuilder builder;
    builder.importTexture("volume", TextureDimension::Texture3D, TextureFormat::RGBA16Float);
    transmittance(builder, lut(builder, "transmittance", transmittance_lut_extent, true));
    expectRejected(std::move(builder), {"imported texture volume", "is 3D"});
}

TEST_F(RenderGraphCompileTest, RejectsAGraphicsPassWhoseAttachmentsDifferInExtent) {
    auto lit = asset::AssetService::load<material::Material>("materials/default_lit");
    ASSERT_TRUE(lit) << lit.unwrap_err();
    const std::string surface = lit.unwrap()->surface();
    auto shadow_variant = material::materialProgramVariant(geometryIdentity(staticMeshKind()), nullptr);
    ASSERT_TRUE(shadow_variant) << shadow_variant.unwrap_err();
    auto forward_variant = material::materialProgramVariant(geometryIdentity(staticMeshKind()), &surface);
    ASSERT_TRUE(forward_variant) << forward_variant.unwrap_err();
    // Compile rejects the extents before it binds anything, so the placeholders never run.
    const PlaceholderBinder unbound = [](program::ProgramBindingSet &, const program::ProgramExecutable &,
                                         const std::string &) -> Result<Unit, std::string> { return Ok(unit); };
    RenderGraphBuilder builder;
    const GraphTexture shadow_map = builder.createTexture(
        {"shadow_map", TextureDimension::Texture2D, TextureFormat::D32Float, std::array<u32, 3>{64, 64, 1}});
    const auto frame = [&](const char *name, TextureFormat format, u32 divisor) {
        return builder.createTexture(
            {name, TextureDimension::Texture2D, format, FrameRelative{divisor}, TextureLifetime::Frame, true});
    };
    builder
        .addPass({"shadow", FrameStage::Shadows, "programs/materials/shadow", shadow_variant.unwrap(),
                  GraphPassKind::Recorded})
        .perDraw("geometry.", unbound)
        .perDraw("instances.", unbound)
        .perDraw("cascade.")
        .value("view")
        .value("shadows")
        .depth({shadow_map});
    builder
        .addPass({"forward", FrameStage::Opaque,
                  material::materialProgramId(material::MaterialContext::Forward, surface).string(),
                  forward_variant.unwrap(), GraphPassKind::Recorded})
        .perDraw("geometry.", unbound)
        .perDraw("instances.", unbound)
        .perDraw("material.", unbound)
        .value("view")
        .value("lighting")
        .value("shadows")
        .texture("shadow_map", shadow_map)
        .texture("sky_irradiance", imported(builder, "sky_irradiance", TextureFormat::RGBA16Float))
        .texture("environment",
                 builder.importTexture("environment", TextureDimension::Cube, TextureFormat::RGBA16Float))
        .sampler("environment_sampler", SamplerDescriptor3D{})
        .depth({frame("scene_depth", TextureFormat::D32Float, 1)})
        .color({0, frame("hdr_color", TextureFormat::RGBA16Float, 1)})
        .color({1, frame("object_ids", TextureFormat::R32UInt, 2)});
    expectRejected(std::move(builder), {"pass forward", "different extents"});
}

} // namespace
} // namespace vernon::render

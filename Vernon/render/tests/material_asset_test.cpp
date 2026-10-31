#include "asset/asset_service.h"
#include "backends/runtime.h"
#include "render/frame/geometry_kind_passes.h"
#include "render/material/asset/material_binding.h"
#include "render/material/asset/material_provider.h"
#include "render/material/asset/surface_material.h"
#include "render/scene/mesh_geometry.h"
#include "render/scene/terrain_patch.h"
#include "testing/common.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstring>
#include <fstream>
#include <utility>

namespace vernon::render::material {
namespace {

constexpr const char *default_lit_surface = "frontend.python.engine.render.shader.surfaces:DefaultLitSurface";
constexpr const char *unlit_surface = "frontend.python.engine.render.shader.surfaces:UnlitSurface";

nlohmann::json materialJson() {
    return {
        {"schema_version", 1},
        {"type", "material"},
        {"id", "materials/test"},
        {"domain", "surface"},
        {"blend", "opaque"},
        {"surface", unlit_surface},
        {"parameters",
         {{"params", {{"color", {1.0, 0.5, 0.25, 1.0}}}}, {"color_map", "textures/white"}, {"color_sampler", {}}}},
    };
}

Material parsed(const nlohmann::json &json) {
    auto material = Material::parse(json);
    EXPECT_TRUE(material) << (material ? "" : material.unwrap_err());
    return std::move(material).unwrap();
}

TEST(MaterialAssetTest, ParsesTheSchema) {
    nlohmann::json json = materialJson();
    json["blend"] = "masked";
    json["opacity_mask"] = {{"texture", "textures/white"}, {"channel", "g"}, {"cutoff", 0.25}};
    const Material material = parsed(json);
    EXPECT_EQ(material.id().string(), "materials/test");
    EXPECT_EQ(material.blend(), MaterialBlend::Masked);
    EXPECT_EQ(material.surface(), unlit_surface);
    ASSERT_TRUE(material.opacityMask());
    EXPECT_EQ(material.opacityMask()->channel, 1);
    EXPECT_FLOAT_EQ(material.opacityMask()->cutoff, 0.25F);
    EXPECT_EQ(material.parameters(), json["parameters"]);
}

TEST(MaterialAssetTest, RejectsSchemaErrors) {
    const std::vector<std::pair<std::function<void(nlohmann::json &)>, std::string>> cases = {
        {[](nlohmann::json &json) { json["schema_version"] = 2; }, "schema_version"},
        {[](nlohmann::json &json) { json["type"] = "texture"; }, "type must be 'material'"},
        {[](nlohmann::json &json) { json["id"] = "/materials/test"; }, "id must be an asset id"},
        {[](nlohmann::json &json) { json["domain"] = "decal"; }, "has no material contexts"},
        {[](nlohmann::json &json) { json["blend"] = "multiply"; }, "blend must be one of"},
        {[](nlohmann::json &json) { json["surface"] = "surfaces.UnlitSurface"; }, "type identity"},
        {[](nlohmann::json &json) { json["surface"] = "surfaces:Unlit:Surface"; }, "type identity"},
        {[](nlohmann::json &json) { json["surface"] = "1surfaces:Unlit"; }, "type identity"},
        {[](nlohmann::json &json) { json["parameters"] = nlohmann::json::array(); }, "parameters must be an object"},
        {[](nlohmann::json &json) { json["blend"] = "masked"; }, "masked needs opacity_mask"},
        {[](nlohmann::json &json) { json["opacity_mask"] = {{"texture", "textures/white"}}; }, "only masked"},
        {[](nlohmann::json &json) { json["shading_model"] = "default_lit"; }, "unknown material key"},
        {[](nlohmann::json &json) {
             json["blend"] = "masked";
             json["opacity_mask"] = {{"texture", "textures/white"}, {"channel", "x"}, {"cutoff", 0.5}};
         },
         "opacity_mask.channel"},
        {[](nlohmann::json &json) {
             json["blend"] = "masked";
             json["opacity_mask"] = {{"texture", "textures/white"}, {"channel", "a"}, {"cutoff", 2.0}};
         },
         "opacity_mask.cutoff"},
    };
    for (const auto &[mutate, message] : cases) {
        nlohmann::json json = materialJson();
        mutate(json);
        auto material = Material::parse(json);
        ASSERT_FALSE(material) << message;
        EXPECT_NE(material.unwrap_err().find(message), std::string::npos) << material.unwrap_err();
    }
}

TEST(MaterialAssetTest, WrittenJsonParsesBackIntoTheSameAsset) {
    nlohmann::json masked = materialJson();
    masked["blend"] = "masked";
    masked["opacity_mask"] = {{"texture", "textures/white"}, {"channel", "g"}, {"cutoff", 0.25}};
    for (const nlohmann::json &json : {materialJson(), masked}) {
        EXPECT_EQ(nlohmann::json(parsed(json).json()), json);
    }

    const nlohmann::json instance = {{"schema_version", 1},
                                     {"type", "material_instance"},
                                     {"id", "materials/test_instance"},
                                     {"parent", "materials/test"},
                                     {"parameters", {{"params", {{"color", {0.0, 1.0, 0.0, 1.0}}}}}}};
    auto desc = MaterialInstanceDesc::parse(instance);
    ASSERT_TRUE(desc) << desc.unwrap_err();
    EXPECT_EQ(nlohmann::json(desc.unwrap().json()), instance);
}

TEST(MaterialAssetTest, ProgramIdsMatchTheCooker) {
    EXPECT_EQ(materialProgramId(MaterialContext::Forward, default_lit_surface).string(),
              "programs/materials/forward/frontend/python/engine/render/shader/surfaces/DefaultLitSurface");
    EXPECT_EQ(materialProgramId(MaterialContext::Depth, default_lit_surface).string(),
              "programs/materials/depth/frontend/python/engine/render/shader/surfaces/DefaultLitSurface");
    EXPECT_EQ(passProgramId(MaterialContext::Depth).string(), "programs/materials/depth");
    EXPECT_EQ(passProgramId(MaterialContext::Shadow).string(), "programs/materials/shadow");
    EXPECT_EQ(requiredContexts(MaterialBlend::Opaque),
              (std::vector<MaterialContext>{MaterialContext::Depth, MaterialContext::Forward}));
    EXPECT_EQ(materialProgramId(MaterialContext::MaskedShadow, default_lit_surface).string(),
              "programs/materials/masked_shadow/frontend/python/engine/render/shader/surfaces/DefaultLitSurface");
    EXPECT_EQ(requiredContexts(MaterialBlend::Masked),
              (std::vector<MaterialContext>{MaterialContext::MaskedDepth, MaterialContext::Forward}));
    EXPECT_EQ(requiredContexts(MaterialBlend::Translucent), std::vector<MaterialContext>{MaterialContext::Translucent});
    EXPECT_EQ(requiredContexts(MaterialBlend::Additive), std::vector<MaterialContext>{MaterialContext::Additive});
}

TEST(MaterialAssetTest, OverridesReplaceLeavesOfExistingParameters) {
    const nlohmann::json base = materialJson()["parameters"];
    auto merged = mergeParameters(base, {{"params", {{"color", {0.0, 0.0, 0.0, 1.0}}}}});
    ASSERT_TRUE(merged) << merged.unwrap_err();
    EXPECT_EQ(merged.unwrap()["params"]["color"], nlohmann::json({0.0, 0.0, 0.0, 1.0}));
    EXPECT_EQ(merged.unwrap()["color_map"], "textures/white");

    auto unknown = mergeParameters(base, {{"params", {{"colour", {0.0, 0.0, 0.0, 1.0}}}}});
    ASSERT_FALSE(unknown);
    EXPECT_NE(unknown.unwrap_err().find("'params.colour' names no parameter"), std::string::npos)
        << unknown.unwrap_err();
    auto reshaped = mergeParameters(base, {{"params", 1.0}});
    ASSERT_FALSE(reshaped);
    EXPECT_NE(reshaped.unwrap_err().find("must keep the parent's shape"), std::string::npos);
}

class MaterialProgramTest : public AppTestEnvironment {
protected:
    static asset::AssetHandle<Material> builtin(const std::string &id) {
        auto material = asset::AssetService::load<Material>(id);
        EXPECT_TRUE(material) << (material ? "" : material.unwrap_err());
        return std::move(material).unwrap();
    }

    static std::shared_ptr<program::ProgramExecutable> forward(const Material &material) {
        auto program = resolveMaterialProgram(MaterialContext::Forward, material, geometryIdentity(staticMeshKind()));
        EXPECT_TRUE(program) << (program ? "" : program.unwrap_err());
        return std::move(program).unwrap();
    }

    static std::string compileError(const program::ProgramExecutable &program, const nlohmann::json &parameters) {
        auto compiled = MaterialBindings::compile(program, parameters);
        return compiled ? std::string{} : compiled.unwrap_err();
    }
};

TEST_F(MaterialProgramTest, BuiltinMaterialsBindEveryRequiredProgram) {
    AssetMaterialResourceResolver resources(backend::Runtime::rhiDevice());
    // Each material's count of texture maps, each with its own sampler.
    for (const auto &[id, maps] :
         std::array<std::pair<const char *, usize>, 5>{{{"materials/default_lit", 5},
                                                        {"materials/default_lit_translucent", 5},
                                                        {"materials/unlit", 1},
                                                        {"materials/unlit_translucent", 1},
                                                        {"materials/terrain", 2}}}) {
        const asset::AssetHandle<Material> material = builtin(id);
        for (const GeometryKindId kind : {staticMeshKind(), skinnedMeshKind(), terrainKind()}) {
            const GeometryIdentity geometry = geometryIdentity(kind);
            for (MaterialContext context : requiredContexts(material->blend())) {
                SCOPED_TRACE(std::string(id) + " " + std::string(contextName(context)) + " " +
                             std::string(geometry.geometry));
                auto program = resolveMaterialProgram(context, *material, geometry);
                ASSERT_TRUE(program) << program.unwrap_err();
                auto compiled = MaterialBindings::compile(*program.unwrap(), material->parameters());
                ASSERT_TRUE(compiled) << compiled.unwrap_err();
                EXPECT_EQ(compiled.unwrap().values().size(), 1U);
                EXPECT_EQ(compiled.unwrap().images().size(), maps);
                EXPECT_EQ(compiled.unwrap().samplers().size(), maps);
                program::ProgramBindingSet bindings(program.unwrap());
                auto bound = bindMaterial(bindings, compiled.unwrap(), resources);
                EXPECT_TRUE(bound) << bound.unwrap_err();
            }
        }
    }
}

TEST_F(MaterialProgramTest, PacksStructParametersInTheReflectedLayout) {
    const asset::AssetHandle<Material> material = builtin("materials/default_lit");
    const auto program = forward(*material);
    nlohmann::json parameters = material->parameters();
    parameters["params"] = {{"base_color", {0.25, 0.5, 0.75, 1.0}},
                            {"emissive", {2.0, 4.0, 8.0}},
                            {"metallic", 1},
                            {"roughness", 0.125},
                            {"normal_scale", 0.5},
                            {"occlusion_strength", 0.75}};
    auto compiled = MaterialBindings::compile(*program, parameters);
    ASSERT_TRUE(compiled) << compiled.unwrap_err();
    const MaterialBindings::Value &value = compiled.unwrap().values().front();
    EXPECT_EQ(value.parameter, "material.params");
    const program::ProgramParameter *reflected = program->findParameter("material.params");
    ASSERT_NE(reflected, nullptr);
    ASSERT_EQ(value.bytes.size(), reflected->value_layout.byte_size);
    for (const program::ProgramValueLeaf &leaf : reflected->value_layout.leaves) {
        ASSERT_EQ(leaf.path.size(), 1U);
        const nlohmann::json &expected = parameters["params"][leaf.path.front().field];
        std::vector<f32> actual(leaf.scalar_count);
        std::memcpy(actual.data(), value.bytes.data() + leaf.byte_offset, actual.size() * sizeof(f32));
        if (expected.is_array()) {
            EXPECT_EQ(actual, expected.get<std::vector<f32>>()) << leaf.path.front().field;
        } else {
            EXPECT_EQ(actual, std::vector<f32>{expected.get<f32>()}) << leaf.path.front().field;
        }
    }
}

TEST_F(MaterialProgramTest, ParametersMustMatchTheReflection) {
    const asset::AssetHandle<Material> material = builtin("materials/default_lit");
    const auto program = forward(*material);
    const std::vector<std::pair<std::function<void(nlohmann::json &)>, std::string>> cases = {
        {[](nlohmann::json &json) { json["sheen_map"] = "textures/white"; },
         "'sheen_map' names no field of the surface type"},
        {[](nlohmann::json &json) { json.erase("base_color_map"); }, "'base_color_map' is missing"},
        {[](nlohmann::json &json) { json["params"].erase("roughness"); }, "'params.roughness' is missing"},
        {[](nlohmann::json &json) { json["params"]["sheen"] = 1.0; }, "'params.sheen' is not a field"},
        {[](nlohmann::json &json) { json["params"]["base_color"] = {1.0, 1.0, 1.0}; }, "must have shape [4]"},
        {[](nlohmann::json &json) { json["params"]["metallic"] = "zero"; }, "'params.metallic' must be a number"},
        {[](nlohmann::json &json) { json["params"] = 1.0; }, "must be a Struct or array"},
        {[](nlohmann::json &json) { json["base_color_map"] = 3; }, "must be a texture asset id"},
        {[](nlohmann::json &json) { json["base_color_map"] = "../white"; }, "normalized logical path"},
        {[](nlohmann::json &json) { json["base_color_sampler"]["wrap"] = "repeat"; }, "unknown sampler field"},
        {[](nlohmann::json &json) { json["base_color_sampler"]["min_filter"] = "cubic"; }, "min_filter must be"},
        {[](nlohmann::json &json) { json["base_color_sampler"]["max_anisotropy"] = 32; }, "max_anisotropy"},
    };
    for (const auto &[mutate, message] : cases) {
        nlohmann::json parameters = material->parameters();
        mutate(parameters);
        const std::string error = compileError(*program, parameters);
        EXPECT_NE(error.find(message), std::string::npos) << "expected '" << message << "', got '" << error << "'";
    }
}

TEST_F(MaterialProgramTest, MissingProgramsNameTheBundle) {
    nlohmann::json json = materialJson();
    json["surface"] = "content.missing:Surface";
    const Material material = parsed(json);
    auto missing = resolveMaterialProgram(MaterialContext::Forward, material, geometryIdentity(staticMeshKind()));
    ASSERT_FALSE(missing);
    EXPECT_NE(missing.unwrap_err().find("needs Program programs/materials/forward/content/missing/Surface"),
              std::string::npos)
        << missing.unwrap_err();

    const asset::AssetHandle<Material> lit = builtin("materials/default_lit");
    constexpr GeometryIdentity unknown_geometry{"content.missing:Geometry", "content.missing:SurfaceData"};
    auto variant = resolveMaterialProgram(MaterialContext::Forward, *lit, unknown_geometry);
    ASSERT_FALSE(variant);
    EXPECT_NE(variant.unwrap_err().find("has no variant for geometry content.missing:Geometry"), std::string::npos)
        << variant.unwrap_err();
}

TEST_F(MaterialProgramTest, LitMaterialsDeriveFromTheBuiltinLitMaterials) {
    SamplerDescriptor2D nearest;
    nearest.address_modes = {SamplerAddressMode::ClampToEdge, SamplerAddressMode::MirroredRepeat};
    nearest.min_filter = SamplerFilter::Nearest;
    nearest.mipmap_mode = SamplerMipmapMode::Nearest;
    nearest.max_anisotropy = 4.0F;
    LitMaterialDesc desc;
    desc.base_color = {0.5F, 0.25F, 1.0F, 0.5F};
    desc.normal_map = MaterialTexture{asset::AssetId("textures/flat_normal"), nearest};
    auto opaque = makeLitMaterial(desc);
    ASSERT_TRUE(opaque) << opaque.unwrap_err();
    EXPECT_EQ(opaque.unwrap().material().id().string(), "materials/default_lit");
    EXPECT_EQ(opaque.unwrap().parameters()["params"]["base_color"], nlohmann::json({0.5, 0.25, 1.0, 0.5}));
    EXPECT_EQ(opaque.unwrap().parameters()["normal_map"], "textures/flat_normal");
    auto compiled = MaterialBindings::compile(*forward(opaque.unwrap().material()), opaque.unwrap().parameters());
    ASSERT_TRUE(compiled) << compiled.unwrap_err();
    const auto sampler = std::find_if(compiled.unwrap().samplers().begin(), compiled.unwrap().samplers().end(),
                                      [](const auto &bound) { return bound.parameter == "material.normal_sampler"; });
    ASSERT_NE(sampler, compiled.unwrap().samplers().end());
    EXPECT_TRUE(sampler->descriptor == nearest);

    auto same = makeLitMaterial(desc);
    ASSERT_TRUE(same) << same.unwrap_err();
    EXPECT_EQ(same.unwrap().id().string(), opaque.unwrap().id().string());
    desc.roughness = 0.25F;
    auto rougher = makeLitMaterial(desc);
    ASSERT_TRUE(rougher) << rougher.unwrap_err();
    EXPECT_NE(rougher.unwrap().id().string(), opaque.unwrap().id().string());

    // The mask reads the map alone, so the base color's alpha of 0.5 doubles the cutoff.
    desc.blend = MaterialBlend::Masked;
    desc.alpha_cutoff = 0.25F;
    desc.base_color_map = MaterialTexture{asset::AssetId("textures/flat_normal"), {}};
    auto masked = makeLitMaterial(desc);
    ASSERT_TRUE(masked) << masked.unwrap_err();
    EXPECT_EQ(masked.unwrap().material().blend(), MaterialBlend::Masked);
    EXPECT_EQ(masked.unwrap().material().surface(), default_lit_surface);
    ASSERT_TRUE(masked.unwrap().material().opacityMask());
    EXPECT_EQ(masked.unwrap().material().opacityMask()->texture.string(), "textures/flat_normal");
    EXPECT_EQ(masked.unwrap().material().opacityMask()->channel, 3U);
    EXPECT_FLOAT_EQ(masked.unwrap().material().opacityMask()->cutoff, 0.5F);

    desc.blend = MaterialBlend::Translucent;
    auto translucent = makeLitMaterial(desc);
    ASSERT_TRUE(translucent) << translucent.unwrap_err();
    EXPECT_EQ(translucent.unwrap().material().id().string(), "materials/default_lit_translucent");
    desc.blend = MaterialBlend::Additive;
    EXPECT_FALSE(makeLitMaterial(desc));
}

TEST_F(MaterialProgramTest, LitMaterialsDeriveFromANamedParentWithTheLitParameters) {
    LitMaterialDesc desc;
    desc.base_color = {0.5F, 0.75F, 0.25F, 1.0F};
    desc.blend = MaterialBlend::Masked;
    desc.parent = asset::AssetId("materials/foliage_leaves");
    auto leaves = makeLitMaterial(desc);
    ASSERT_TRUE(leaves) << leaves.unwrap_err();
    const Material &material = leaves.unwrap().material();
    EXPECT_EQ(material.blend(), MaterialBlend::Masked);
    EXPECT_EQ(material.surface(), "frontend.python.engine.render.shader.surfaces:FoliageSurface");
    EXPECT_GT(material.maxVertexOffset(), 0.0);
    EXPECT_EQ(leaves.unwrap().parameters()["params"]["base_color"], nlohmann::json({0.5, 0.75, 0.25, 1.0}));
    EXPECT_TRUE(leaves.unwrap().parameters().contains("wind"));
    auto compiled = MaterialBindings::compile(*forward(material), leaves.unwrap().parameters());
    EXPECT_TRUE(compiled) << compiled.unwrap_err();

    desc.parent = none;
    auto lit = makeLitMaterial(desc);
    ASSERT_TRUE(lit) << lit.unwrap_err();
    EXPECT_NE(lit.unwrap().material().id().string(), material.id().string());

    desc.blend = MaterialBlend::Translucent;
    desc.parent = asset::AssetId("materials/foliage_leaves");
    EXPECT_FALSE(makeLitMaterial(desc));
    desc.blend = MaterialBlend::Opaque;
    desc.parent = asset::AssetId("materials/unlit");
    EXPECT_FALSE(makeLitMaterial(desc));
}

TEST_F(MaterialProgramTest, UnlitMaterialsDeriveFromTheBuiltinUnlitMaterials) {
    UnlitMaterialDesc desc;
    desc.color = {0.25F, 0.5F, 0.75F, 1.0F};
    auto opaque = makeUnlitMaterial(desc);
    ASSERT_TRUE(opaque) << opaque.unwrap_err();
    EXPECT_EQ(opaque.unwrap().material().id().string(), "materials/unlit");
    EXPECT_EQ(opaque.unwrap().parameters()["params"]["color"], nlohmann::json({0.25, 0.5, 0.75, 1.0}));
    EXPECT_EQ(opaque.unwrap().parameters()["color_map"], "textures/white");

    desc.color_map = MaterialTexture{asset::AssetId("textures/flat_normal"), {}};
    auto mapped = makeUnlitMaterial(desc);
    ASSERT_TRUE(mapped) << mapped.unwrap_err();
    EXPECT_EQ(mapped.unwrap().parameters()["color_map"], "textures/flat_normal");
    EXPECT_NE(mapped.unwrap().id().string(), opaque.unwrap().id().string());
    auto compiled = MaterialBindings::compile(*forward(mapped.unwrap().material()), mapped.unwrap().parameters());
    ASSERT_TRUE(compiled) << compiled.unwrap_err();

    desc.blend = MaterialBlend::Translucent;
    auto translucent = makeUnlitMaterial(desc);
    ASSERT_TRUE(translucent) << translucent.unwrap_err();
    EXPECT_EQ(translucent.unwrap().material().id().string(), "materials/unlit_translucent");
    desc.blend = MaterialBlend::Additive;
    auto additive = makeUnlitMaterial(desc);
    ASSERT_TRUE(additive) << additive.unwrap_err();
    EXPECT_EQ(additive.unwrap().material().id().string(), "materials/unlit_additive");
    desc.blend = MaterialBlend::Masked;
    EXPECT_FALSE(makeUnlitMaterial(desc));
}

TEST(SurfaceMaterialTest, BlinnPhongExponentsMapToMicrofacetRoughness) {
    EXPECT_FLOAT_EQ(blinnPhongRoughness(0.0F), 1.0F);
    // n = 30 gives alpha = sqrt(2 / 32) = 0.25, the square of roughness 0.5.
    EXPECT_FLOAT_EQ(blinnPhongRoughness(30.0F), 0.5F);
    EXPECT_LT(blinnPhongRoughness(1000.0F), blinnPhongRoughness(100.0F));
    EXPECT_FLOAT_EQ(blinnPhongRoughness(-5.0F), 1.0F);

    const LitMaterialDesc opaque = phongLitMaterial({0.25F, 0.5F, 0.75F, 1.0F}, 30.0F);
    EXPECT_EQ(opaque.base_color, Eigen::Vector4f(0.25F, 0.5F, 0.75F, 1.0F));
    EXPECT_EQ(opaque.metallic, 0.0F);
    EXPECT_FLOAT_EQ(opaque.roughness, 0.5F);
    EXPECT_EQ(opaque.blend, MaterialBlend::Opaque);
    EXPECT_EQ(phongLitMaterial({1.0F, 1.0F, 1.0F, 0.5F}).blend, MaterialBlend::Translucent);
}

TEST_F(MaterialProgramTest, OnlyOpaqueMaterialsHaveMaskedVariants) {
    const OpacityMask mask{asset::AssetId("textures/white"), 3, 0.5F};
    auto masked = builtin("materials/default_lit")->masked(asset::AssetId("tests/masked"), mask);
    ASSERT_TRUE(masked) << masked.unwrap_err();
    EXPECT_EQ(masked.unwrap().id().string(), "tests/masked");
    EXPECT_EQ(masked.unwrap().blend(), MaterialBlend::Masked);
    EXPECT_EQ(masked.unwrap().parameters(), builtin("materials/default_lit")->parameters());

    auto translucent = builtin("materials/unlit_translucent")->masked(asset::AssetId("tests/masked"), mask);
    ASSERT_FALSE(translucent);
    EXPECT_NE(translucent.unwrap_err().find("is not opaque"), std::string::npos) << translucent.unwrap_err();
    auto overcut = builtin("materials/default_lit")
                       ->masked(asset::AssetId("tests/masked"), {asset::AssetId("textures/white"), 3, 1.5F});
    ASSERT_FALSE(overcut);
    EXPECT_NE(overcut.unwrap_err().find("cutoff in [0, 1]"), std::string::npos) << overcut.unwrap_err();
}

class MaterialInstanceTest : public AppTestEnvironment {
public:
    MaterialInstanceTest() {
        const auto suffix = std::chrono::steady_clock::now().time_since_epoch().count();
        root_ = std::filesystem::temp_directory_path() / ("vernon_material_instance_" + std::to_string(suffix));
        std::filesystem::create_directories(root_);
    }
    MaterialInstanceTest(const MaterialInstanceTest &) = delete;
    MaterialInstanceTest &operator=(const MaterialInstanceTest &) = delete;
    MaterialInstanceTest(MaterialInstanceTest &&) = delete;
    MaterialInstanceTest &operator=(MaterialInstanceTest &&) = delete;
    ~MaterialInstanceTest() override { std::filesystem::remove_all(root_); }

protected:
    void write(const std::string &name, const std::string &id, const std::string &parent,
               const nlohmann::json &parameters) const {
        const nlohmann::json json = {{"schema_version", 1},
                                     {"type", "material_instance"},
                                     {"id", id},
                                     {"parent", parent},
                                     {"parameters", parameters}};
        std::ofstream(root_ / (name + ".material_instance.json")) << json.dump(2);
    }

    Result<Unit, std::string> mount() const { return asset::AssetService::mount(root_); }

private:
    std::filesystem::path root_;
};

TEST_F(MaterialInstanceTest, InstanceChainsMergeOverParentParameters) {
    write("rough", "materials/rough", "materials/default_lit", {{"params", {{"roughness", 0.9}}}});
    write("rough_red", "materials/rough_red", "materials/rough", {{"params", {{"base_color", {1, 0, 0, 1}}}}});
    auto mounted = mount();
    ASSERT_TRUE(mounted) << mounted.unwrap_err();

    auto instance = asset::AssetService::load<MaterialInstance>("materials/rough_red");
    ASSERT_TRUE(instance) << instance.unwrap_err();
    const nlohmann::json &params = instance.unwrap()->parameters()["params"];
    EXPECT_EQ(params["roughness"], 0.9);
    EXPECT_EQ(params["base_color"], nlohmann::json({1, 0, 0, 1}));
    EXPECT_EQ(params["metallic"], 0.0);
    EXPECT_EQ(instance.unwrap()->material().id().string(), "materials/default_lit");

    auto material = asset::AssetService::load<MaterialInstance>("materials/unlit");
    ASSERT_TRUE(material) << material.unwrap_err();
    EXPECT_EQ(material.unwrap()->parameters(), material.unwrap()->material().parameters());
    EXPECT_TRUE(asset::AssetService::validate());
}

TEST_F(MaterialInstanceTest, InvalidChainsAreRejected) {
    write("typo", "materials/typo", "materials/default_lit", {{"params", {{"rougness", 0.9}}}});
    write("loop_a", "materials/loop_a", "materials/loop_b", nlohmann::json::object());
    write("loop_b", "materials/loop_b", "materials/loop_a", nlohmann::json::object());
    write("shadow", "materials/unlit", "materials/default_lit", nlohmann::json::object());
    write("orphan", "materials/orphan", "materials/none", nlohmann::json::object());
    auto mounted = mount();
    ASSERT_TRUE(mounted) << mounted.unwrap_err();
    const std::vector<std::pair<std::string, std::string>> cases = {
        {"materials/typo", "'params.rougness' names no parameter"},
        {"materials/loop_a", "cyclic"},
        {"materials/unlit", "names both a Material and a MaterialInstance"},
        {"materials/orphan", "Unknown MaterialInstance asset id: materials/none"},
    };
    for (const auto &[id, message] : cases) {
        auto instance = asset::AssetService::load<MaterialInstance>(id);
        ASSERT_FALSE(instance) << id;
        EXPECT_NE(instance.unwrap_err().find(message), std::string::npos) << instance.unwrap_err();
    }
}

} // namespace
} // namespace vernon::render::material

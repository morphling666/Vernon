#include "env.h"
#include "model/import/importer.h"
#include "model/model.h"
#include "model/model_asset_providers.h"
#include "model/model_cook.h"
#include "render/material/asset/material_provider.h"
#include "render/material/asset/surface_material.h"
#include "render/scene/mesh_geometry.h"
#include "render/texture/asset/texture_compiler.h"
#include "render/texture/asset/texture_cook.h"
#include "utils/file_io.h"

#include <nlohmann/json.hpp>

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <fstream>
#include <functional>
#include <set>
#include <variant>

namespace vernon {
namespace {

const std::filesystem::path test_models = std::filesystem::path(vernon_base_dir) / "assets/tests/models";

class TemporaryRoot {
public:
    TemporaryRoot() {
        static std::atomic<u64> counter{0};
        const auto suffix = std::chrono::steady_clock::now().time_since_epoch().count();
        path = std::filesystem::temp_directory_path() /
               ("vernon_model_cook_" + std::to_string(suffix) + "_" + std::to_string(counter++));
        std::filesystem::create_directories(path);
    }
    TemporaryRoot(const TemporaryRoot &) = delete;
    TemporaryRoot &operator=(const TemporaryRoot &) = delete;
    TemporaryRoot(TemporaryRoot &&) = delete;
    TemporaryRoot &operator=(TemporaryRoot &&) = delete;
    ~TemporaryRoot() { std::filesystem::remove_all(path); }

    std::set<std::string> files() const {
        std::set<std::string> found;
        for (const auto &entry : std::filesystem::recursive_directory_iterator(path)) {
            if (entry.is_regular_file()) {
                found.insert(entry.path().lexically_relative(path).generic_string());
            }
        }
        return found;
    }

    std::filesystem::path path;
};

void writeJson(const std::filesystem::path &path, const nlohmann::json &json) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream(path) << json.dump(2);
}

nlohmann::json readJson(const std::filesystem::path &path) {
    return nlohmann::json::parse(utils::readFile(path).expect("the file is readable"));
}

/// Copies the test model directory `model` to `directory` under `source` and declares its `file` as the model `id`.
void addModel(const TemporaryRoot &source, const std::string &directory, const std::string &model,
              const std::string &file, const std::string &id) {
    std::filesystem::copy(test_models / model, source.path / directory, std::filesystem::copy_options::recursive);
    writeJson(source.path / directory / (directory + ".model.json"),
              {{"schema_version", 1}, {"type", "model"}, {"id", id}, {"source", file}});
}

class ModelCookTest : public ::testing::Test {
protected:
    ModelCookTest() { world_.addDerivation<TransformHierarchy>(); }

    void SetUp() override {
        asset::AssetServiceConfig config;
        ASSERT_TRUE(render::material::addMaterialAssetProviders(config));
        ASSERT_TRUE(addSceneAssetProviders(config));
        config.mounts = {vernon_base_dir + "assets/builtin/"};
        auto initialized = asset::AssetService::init(std::move(config));
        ASSERT_TRUE(initialized) << initialized.unwrap_err();
    }
    void TearDown() override { asset::AssetService::destroy(); }

    Result<CookSummary, std::string> cookModels() const {
        return cookAssets({source_.path}, cooked_.path, {modelCookKind()});
    }

    CookSummary cook() const {
        auto cooked = cookModels();
        EXPECT_TRUE(cooked) << cooked.unwrap_err();
        return cooked ? cooked.unwrap() : CookSummary{};
    }

    std::filesystem::path record(const std::string &id) const { return cooked_.path / (id + ".model.cooked.json"); }

    TemporaryRoot source_;
    TemporaryRoot cooked_;
    world::World world_{world::WorldOptions{1}};
};

/// What the cook writes for the model file at `path`, whose images are distinct files: its split, and each material
/// as an instance id with the instance built over the images cooked as `<id>/textures/<stem>`.
struct ExpectedModel {
    ModelAssets split;
    std::vector<std::pair<asset::AssetId, render::material::MaterialInstance>> materials;
};

ExpectedModel expectedModel(const std::filesystem::path &path, const std::string &id) {
    const ImportedScene scene = importFile(path).expect("the test model imports");
    ExpectedModel expected;
    std::vector<asset::AssetId> material_ids;
    LeafNames material_leaves;
    LeafNames texture_leaves;
    for (const ImportedMaterial &material : scene.materials) {
        auto desc = resolveMaterial(
            material, [&](const ImportedTexture &texture) -> Result<render::material::MaterialTexture, std::string> {
                const auto *file = std::get_if<std::filesystem::path>(&texture.source);
                if (file == nullptr) {
                    return Err("the test models reference image files");
                }
                const std::string leaf = texture_leaves.take(file->stem().string(), "image");
                return Ok(render::material::MaterialTexture{asset::AssetId(id + "/textures/" + leaf), texture.sampler});
            });
        material_ids.emplace_back(id + "/materials/" + material_leaves.take(material.name, "material"));
        expected.materials.emplace_back(
            material_ids.back(),
            render::material::makeLitMaterial(desc.expect("the material resolves")).expect("the material builds"));
    }
    expected.split = splitScene(scene, asset::AssetId(id), material_ids).expect("the test model splits");
    return expected;
}

TEST_F(ModelCookTest, CookedModelsLoadAsTheirSplitImportsAndSpawn) {
    addModel(source_, "cube", "gltf/cube", "cube2.gltf", "tests/cube");
    addModel(source_, "skin", "gltf/simple_skin", "scene.gltf", "tests/skin");
    const CookSummary summary = cook();
    EXPECT_EQ(summary.compiled, 2U);
    ASSERT_TRUE(asset::AssetService::mount(cooked_.path));

    for (const auto &[file, id] : {std::pair<std::filesystem::path, std::string>{"cube/cube2.gltf", "tests/cube"},
                                   {"skin/scene.gltf", "tests/skin"}}) {
        const ExpectedModel model = expectedModel(source_.path / file, id);
        const ModelAssets &expected = model.split;
        auto prefab = asset::AssetService::load<PrefabAsset>(id);
        ASSERT_TRUE(prefab) << prefab.unwrap_err();
        ASSERT_EQ(prefab.unwrap()->nodes.size(), expected.prefab.nodes.size()) << id;
        for (usize index = 0; index < expected.prefab.nodes.size(); ++index) {
            const PrefabAsset::Node &node = prefab.unwrap()->nodes[index];
            const PrefabAsset::Node &want = expected.prefab.nodes[index];
            EXPECT_EQ(node.name, want.name);
            EXPECT_EQ(node.parent.index(), want.parent.index());
            EXPECT_TRUE(utils::matrix(node.parent_from_local).isApprox(utils::matrix(want.parent_from_local)));
            ASSERT_EQ(node.renderers.size(), want.renderers.size());
            for (usize drawn = 0; drawn < want.renderers.size(); ++drawn) {
                EXPECT_EQ(node.renderers[drawn].mesh.string(), want.renderers[drawn].mesh.string());
                const Option<usize> &skeleton = node.renderers[drawn].skeleton;
                ASSERT_EQ(skeleton.has_value(), want.renderers[drawn].skeleton.has_value());
                if (skeleton) {
                    EXPECT_EQ(*skeleton, *want.renderers[drawn].skeleton);
                }
            }
        }
        for (const auto &[mesh_id, want] : expected.meshes) {
            auto mesh = asset::AssetService::load<MeshAsset>(mesh_id);
            ASSERT_TRUE(mesh) << mesh.unwrap_err();
            EXPECT_EQ(render::geometryMesh(mesh.unwrap()->geometry)->pointCount(),
                      render::geometryMesh(want.geometry)->pointCount());
            EXPECT_EQ(mesh.unwrap()->materials, want.materials);
            EXPECT_EQ(mesh.unwrap()->skin.has_value(), want.skin.has_value());
        }
        for (const auto &[skeleton_id, want] : expected.skeletons) {
            auto skeleton = asset::AssetService::load<SkeletonAsset>(skeleton_id);
            ASSERT_TRUE(skeleton) << skeleton.unwrap_err();
            EXPECT_EQ(skeleton.unwrap()->bones.size(), want.bones.size());
        }
        for (const auto &[animation_id, want] : expected.animations) {
            auto animation = asset::AssetService::load<AnimationAsset>(animation_id);
            ASSERT_TRUE(animation) << animation.unwrap_err();
            EXPECT_EQ(animation.unwrap()->channels.size(), want.channels.size());
        }
        for (const auto &[material_id, want] : model.materials) {
            auto instance = asset::AssetService::load<render::material::MaterialInstance>(material_id);
            ASSERT_TRUE(instance) << instance.unwrap_err();
            EXPECT_EQ(instance.unwrap()->parameters(), want.parameters());
            EXPECT_EQ(instance.unwrap()->material().id().string(), want.material().id().string());
        }
        EXPECT_FALSE(expected.meshes.empty()) << id;

        auto spawned = spawn(world_, *prefab.unwrap());
        ASSERT_TRUE(spawned) << spawned.unwrap_err();
        EXPECT_EQ(spawned.unwrap().skeletons.size(), expected.prefab.skeletons.size());
    }
}

TEST_F(ModelCookTest, ImagesCookIntoTexturesOfTheirModel) {
    addModel(source_, "cube", "gltf/cube", "cube2.gltf", "tests/cube");
    cook();

    auto texture = render::parseCookedTextureManifest(cooked_.path / "tests/cube/textures/checker.texture.cooked.json");
    ASSERT_TRUE(texture) << texture.unwrap_err();
    EXPECT_EQ(texture.unwrap().id, "tests/cube/textures/checker");
    const std::string image = utils::readFile(source_.path / "cube/checker.png").expect("the image is readable");
    const ImportedScene scene = importFile(source_.path / "cube/cube2.gltf").expect("the test model imports");
    ASSERT_TRUE(scene.materials.at(0).maps.base_color);
    const render::TextureImportOptions &options = scene.materials[0].maps.base_color->options;
    const auto *bytes = reinterpret_cast<const u8 *>(image.data());
    auto compiled = render::TextureCompiler().compileImage(bytes, image.size(), options);
    ASSERT_TRUE(compiled) << compiled.unwrap_err();
    auto artifact = render::readTextureArtifact(texture.unwrap().artifact_path,
                                                render::textureImportHash(bytes, image.size(), options));
    ASSERT_TRUE(artifact) << artifact.unwrap_err();
    EXPECT_EQ(artifact.unwrap().payload, compiled.unwrap().payload);
}

TEST_F(ModelCookTest, MaskedMaterialsCookBesideTheInstancesDerivingFromThem) {
    addModel(source_, "cube", "gltf/cube", "cube2.gltf", "tests/cube");
    nlohmann::json gltf = readJson(source_.path / "cube/cube2.gltf");
    gltf["materials"][0]["alphaMode"] = "MASK";
    gltf["materials"][0]["alphaCutoff"] = 0.25;
    writeJson(source_.path / "cube/cube2.gltf", gltf);
    cook();
    ASSERT_TRUE(asset::AssetService::mount(cooked_.path));

    const std::string leaf = LeafNames().take(
        importFile(source_.path / "cube/cube2.gltf").expect("imports").materials.at(0).name, "material");
    auto instance = asset::AssetService::load<render::material::MaterialInstance>("tests/cube/materials/" + leaf);
    ASSERT_TRUE(instance) << instance.unwrap_err();
    const render::material::Material &masked = instance.unwrap()->material();
    EXPECT_EQ(masked.id().string(), "tests/cube/materials/masked/" + leaf);
    EXPECT_EQ(masked.blend(), render::material::MaterialBlend::Masked);
    ASSERT_TRUE(masked.opacityMask());
    EXPECT_EQ(masked.opacityMask()->texture.string(), "tests/cube/textures/checker");
    EXPECT_FLOAT_EQ(masked.opacityMask()->cutoff, 0.25F);
}

TEST_F(ModelCookTest, MaterialsDeriveFromTheMaterialTheirExtrasName) {
    addModel(source_, "cube", "gltf/cube", "cube2.gltf", "tests/cube");
    nlohmann::json gltf = readJson(source_.path / "cube/cube2.gltf");
    gltf["materials"][0]["alphaMode"] = "MASK";
    gltf["materials"][0]["extras"] = {{"vernon_material", "materials/foliage_leaves"}};
    writeJson(source_.path / "cube/cube2.gltf", gltf);
    cook();
    ASSERT_TRUE(asset::AssetService::mount(cooked_.path));

    const std::string leaf = LeafNames().take(
        importFile(source_.path / "cube/cube2.gltf").expect("imports").materials.at(0).name, "material");
    auto instance = asset::AssetService::load<render::material::MaterialInstance>("tests/cube/materials/" + leaf);
    ASSERT_TRUE(instance) << instance.unwrap_err();
    const render::material::Material &masked = instance.unwrap()->material();
    EXPECT_EQ(masked.blend(), render::material::MaterialBlend::Masked);
    EXPECT_EQ(masked.surface(), "frontend.python.engine.render.shader.surfaces:FoliageSurface");
    EXPECT_GT(masked.maxVertexOffset(), 0.0);
    EXPECT_TRUE(instance.unwrap()->parameters().contains("wind"));

    gltf["materials"][0]["extras"]["vernon_material"] = "materials/unlit";
    writeJson(source_.path / "cube/cube2.gltf", gltf);
    const ImportedScene unlit = importFile(source_.path / "cube/cube2.gltf").expect("imports");
    EXPECT_FALSE(buildMaterial(unlit.materials.at(0)));
}

TEST_F(ModelCookTest, UnchangedModelsAreNotImportedAgainAndAnyFileBesideTheSourceRecooks) {
    addModel(source_, "cube", "gltf/cube", "cube2.gltf", "tests/cube");
    cook();
    const std::filesystem::file_time_type cooked_at = std::filesystem::last_write_time(record("tests/cube"));

    const CookSummary again = cook();
    EXPECT_EQ(again.compiled, 0U);
    EXPECT_EQ(again.up_to_date, 1U);
    EXPECT_EQ(again.removed, 0U);
    EXPECT_EQ(std::filesystem::last_write_time(record("tests/cube")), cooked_at);

    std::ofstream(source_.path / "cube/notes.txt") << "the cube's material library could be here";
    const CookSummary changed = cook();
    EXPECT_EQ(changed.compiled, 1U);
    EXPECT_EQ(changed.removed, 0U);
}

TEST_F(ModelCookTest, DeletingAnOutputRecooksItsModel) {
    addModel(source_, "cube", "gltf/cube", "cube2.gltf", "tests/cube");
    cook();
    const nlohmann::json outputs = readJson(record("tests/cube"))["outputs"];
    ASSERT_FALSE(outputs.empty());
    std::filesystem::remove(cooked_.path / outputs.back().get<std::string>());

    EXPECT_EQ(cook().compiled, 1U);
    EXPECT_TRUE(std::filesystem::is_regular_file(cooked_.path / outputs.back().get<std::string>()));
}

TEST_F(ModelCookTest, PruningRemovesOnlyCookedFilesNoModelProduces) {
    addModel(source_, "cube", "gltf/cube", "cube2.gltf", "tests/cube");
    addModel(source_, "skin", "gltf/simple_skin", "scene.gltf", "tests/skin");
    std::filesystem::create_directories(cooked_.path / "programs");
    std::ofstream(cooked_.path / "programs/other.program.json") << "{}";
    cook();
    const usize skin_files = readJson(record("tests/skin"))["outputs"].size() + 1;
    std::set<std::string> kept;
    for (const std::string &file : cooked_.files()) {
        if (file.rfind("tests/skin", 0) != 0) {
            kept.insert(file);
        }
    }

    std::filesystem::remove(source_.path / "skin/skin.model.json");
    const CookSummary pruned = cook();
    EXPECT_EQ(pruned.up_to_date, 1U);
    EXPECT_EQ(pruned.removed, skin_files);
    EXPECT_EQ(cooked_.files(), kept);
}

TEST_F(ModelCookTest, DuplicateAndNestedIdsFailBeforeAnythingIsWritten) {
    addModel(source_, "cube", "gltf/cube", "cube2.gltf", "tests/cube");
    addModel(source_, "skin", "gltf/simple_skin", "scene.gltf", "tests/cube");
    auto duplicate = cookModels();
    ASSERT_FALSE(duplicate);
    EXPECT_NE(duplicate.unwrap_err().find("is also declared by"), std::string::npos) << duplicate.unwrap_err();

    writeJson(source_.path / "skin/skin.model.json",
              {{"schema_version", 1}, {"type", "model"}, {"id", "tests/cube/skin"}, {"source", "scene.gltf"}});
    auto nested = cookModels();
    ASSERT_FALSE(nested);
    EXPECT_NE(nested.unwrap_err().find("is named under the asset of"), std::string::npos) << nested.unwrap_err();
    EXPECT_TRUE(cooked_.files().empty());
}

TEST_F(ModelCookTest, ManifestsRejectSchemaErrors) {
    std::filesystem::copy(test_models / "gltf/cube", source_.path, std::filesystem::copy_options::recursive);
    const nlohmann::json valid = {
        {"schema_version", 1}, {"type", "model"}, {"id", "tests/cube"}, {"source", "cube2.gltf"}};
    const std::filesystem::path path = source_.path / "cube.model.json";
    writeJson(path, valid);
    auto parsed = ModelManifest::parse(path);
    ASSERT_TRUE(parsed) << parsed.unwrap_err();
    EXPECT_EQ(parsed.unwrap().source, (source_.path / "cube2.gltf").lexically_normal());

    const std::vector<std::pair<std::function<void(nlohmann::json &)>, std::string>> cases = {
        {[](nlohmann::json &json) { json["schema_version"] = 2; }, "schema_version must be 1"},
        {[](nlohmann::json &json) { json["type"] = "texture"; }, "type must be 'model'"},
        {[](nlohmann::json &json) { json["id"] = "/tests/cube"; }, "id must be an asset id:"},
        {[](nlohmann::json &json) { json["source"] = "missing.gltf"; }, "is not a file"},
        {[](nlohmann::json &json) { json["options"] = nlohmann::json::object(); }, "unknown model key 'options'"},
    };
    for (const auto &[mutate, message] : cases) {
        nlohmann::json json = valid;
        mutate(json);
        writeJson(path, json);
        auto manifest = ModelManifest::parse(path);
        ASSERT_FALSE(manifest) << message;
        EXPECT_NE(manifest.unwrap_err().find(message), std::string::npos) << manifest.unwrap_err();
    }
}

} // namespace
} // namespace vernon

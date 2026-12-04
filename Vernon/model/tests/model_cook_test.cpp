#include "env.h"
#include "model/asset_cook.h"
#include "model/import/importer.h"
#include "model/model.h"
#include "model/model_asset_providers.h"
#include "model/model_cook.h"
#include "model/model_import.h"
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

/// Copies the test model directory `model` to `directory` under `source`, the folder its import reads.
std::filesystem::path copyModel(const TemporaryRoot &source, const std::string &directory, const std::string &model) {
    const std::filesystem::path copied = source.path / "raw" / directory;
    std::filesystem::create_directories(copied.parent_path());
    std::filesystem::copy(test_models / model, copied, std::filesystem::copy_options::recursive);
    return copied;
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

    /// Imports the model file `file` as `id` into the Layer 2 folder `directory` of the source root.
    void addModel(const std::filesystem::path &file, const std::string &directory, const std::string &id) const {
        auto scene = importFile(file);
        ASSERT_TRUE(scene) << scene.unwrap_err();
        auto imported = importScene(scene.unwrap(), asset::AssetId(id), source_.path / "layer2" / directory,
                                    {file.filename().string(), 0, "gltf", {}}, false);
        ASSERT_TRUE(imported) << imported.unwrap_err();
    }
    Result<CookSummary, std::string> cookModels() const {
        return cookAssets({source_.path / "layer2"}, cooked_.path, assetCookKinds());
    }
    CookSummary cook() const {
        auto cooked = cookModels();
        EXPECT_TRUE(cooked) << cooked.unwrap_err();
        return cooked ? cooked.unwrap() : CookSummary{};
    }
    /// Mounts the cooked root and the imported documents, which the runtime reads from their authored root.
    void mount() const {
        ASSERT_TRUE(asset::AssetService::mount(cooked_.path));
        ASSERT_TRUE(asset::AssetService::mount(source_.path / "layer2"));
    }
    std::filesystem::path record(const std::string &id, const std::string &type) const {
        return cooked_.path / (id + "." + type + ".cooked.json");
    }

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
    addModel(test_models / "gltf/cube/cube2.gltf", "cube", "tests/cube");
    addModel(test_models / "gltf/simple_skin/scene.gltf", "skin", "tests/skin");
    const CookSummary summary = cook();
    EXPECT_GT(summary.compiled, 2U);
    mount();

    for (const auto &[file, id] :
         {std::pair<std::filesystem::path, std::string>{test_models / "gltf/cube/cube2.gltf", "tests/cube"},
          {test_models / "gltf/simple_skin/scene.gltf", "tests/skin"}}) {
        const ExpectedModel model = expectedModel(file, id);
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

TEST_F(ModelCookTest, MaskedMaterialsImportBesideTheInstancesDerivingFromThem) {
    const std::filesystem::path raw = copyModel(source_, "cube", "gltf/cube");
    nlohmann::json gltf = readJson(raw / "cube2.gltf");
    gltf["materials"][0]["alphaMode"] = "MASK";
    gltf["materials"][0]["alphaCutoff"] = 0.25;
    writeJson(raw / "cube2.gltf", gltf);
    addModel(raw / "cube2.gltf", "cube", "tests/cube");
    cook();
    mount();

    const std::string leaf =
        LeafNames().take(importFile(raw / "cube2.gltf").expect("imports").materials.at(0).name, "material");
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
    const std::filesystem::path raw = copyModel(source_, "cube", "gltf/cube");
    nlohmann::json gltf = readJson(raw / "cube2.gltf");
    gltf["materials"][0]["alphaMode"] = "MASK";
    gltf["materials"][0]["extras"] = {{"vernon_material", "materials/foliage_leaves"}};
    writeJson(raw / "cube2.gltf", gltf);
    addModel(raw / "cube2.gltf", "cube", "tests/cube");
    cook();
    mount();

    const std::string leaf =
        LeafNames().take(importFile(raw / "cube2.gltf").expect("imports").materials.at(0).name, "material");
    auto instance = asset::AssetService::load<render::material::MaterialInstance>("tests/cube/materials/" + leaf);
    ASSERT_TRUE(instance) << instance.unwrap_err();
    const render::material::Material &masked = instance.unwrap()->material();
    EXPECT_EQ(masked.blend(), render::material::MaterialBlend::Masked);
    EXPECT_EQ(masked.surface(), "frontend.python.engine.render.shader.surfaces:FoliageSurface");
    EXPECT_GT(masked.maxVertexOffset(), 0.0);
    EXPECT_TRUE(instance.unwrap()->parameters().contains("wind"));

    gltf["materials"][0]["extras"]["vernon_material"] = "materials/unlit";
    writeJson(raw / "cube2.gltf", gltf);
    const ImportedScene unlit = importFile(raw / "cube2.gltf").expect("imports");
    EXPECT_FALSE(buildMaterial(unlit.materials.at(0)));
}

TEST_F(ModelCookTest, UnchangedAssetsAreNotCookedAgainAndAnEditRecooksItsAsset) {
    addModel(test_models / "gltf/cube/cube2.gltf", "cube", "tests/cube");
    const CookSummary first = cook();
    const std::filesystem::file_time_type cooked_at = std::filesystem::last_write_time(record("tests/cube", "prefab"));

    const CookSummary again = cook();
    EXPECT_EQ(again.compiled, 0U);
    EXPECT_EQ(again.up_to_date, first.compiled);
    EXPECT_EQ(again.removed, 0U);
    EXPECT_EQ(std::filesystem::last_write_time(record("tests/cube", "prefab")), cooked_at);

    // A file no document reads changes nothing; an edited document recooks.
    std::ofstream(source_.path / "layer2/cube/notes.txt") << "notes beside the assets";
    EXPECT_EQ(cook().compiled, 0U);
    const std::filesystem::path prefab = source_.path / "layer2/cube/cube.prefab.json";
    nlohmann::json json = readJson(prefab);
    json["nodes"][0]["translation"] = {0.0, 1.0, 0.0};
    writeJson(prefab, json);
    const CookSummary changed = cook();
    EXPECT_EQ(changed.compiled, 1U);
    EXPECT_EQ(changed.removed, 0U);
}

TEST_F(ModelCookTest, DeletingAnOutputRecooksItsAsset) {
    addModel(test_models / "gltf/cube/cube2.gltf", "cube", "tests/cube");
    cook();
    const nlohmann::json outputs = readJson(record("tests/cube", "prefab"))["outputs"];
    ASSERT_FALSE(outputs.empty());
    std::filesystem::remove(cooked_.path / outputs.back().get<std::string>());

    EXPECT_EQ(cook().compiled, 1U);
    EXPECT_TRUE(std::filesystem::is_regular_file(cooked_.path / outputs.back().get<std::string>()));
}

TEST_F(ModelCookTest, PruningRemovesOnlyCookedFilesNoAssetProduces) {
    addModel(test_models / "gltf/cube/cube2.gltf", "cube", "tests/cube");
    addModel(test_models / "gltf/simple_skin/scene.gltf", "skin", "tests/skin");
    std::filesystem::create_directories(cooked_.path / "programs");
    std::ofstream(cooked_.path / "programs/other.program.json") << "{}";
    const CookSummary first = cook();
    std::set<std::string> kept;
    usize skin_files = 0;
    for (const std::string &file : cooked_.files()) {
        if (file.rfind("tests/skin", 0) != 0) {
            kept.insert(file);
        } else {
            ++skin_files;
        }
    }

    std::filesystem::remove_all(source_.path / "layer2/skin");
    const CookSummary pruned = cook();
    EXPECT_EQ(pruned.compiled, 0U);
    EXPECT_LT(pruned.up_to_date, first.compiled);
    EXPECT_EQ(pruned.removed, skin_files);
    EXPECT_EQ(cooked_.files(), kept);
}

TEST_F(ModelCookTest, TwoManifestsWritingOneFileFail) {
    // A prefab's primitive renderer writes its mesh at `<id>/meshes/<renderer>`, which a mesh document may also name.
    writeJson(source_.path / "layer2/box.prefab.json",
              {{"schema_version", 1},
               {"type", "prefab"},
               {"id", "tests/box"},
               {"nodes",
                {{{"name", "box"}, {"renderers", {{{"name", "lid"}, {"mesh", {{"box", {{"size", {1, 1, 1}}}}}}}}}}}}});
    addModel(test_models / "gltf/cube/cube2.gltf", "cube", "tests/cube");
    std::filesystem::path mesh;
    for (const auto &entry : std::filesystem::recursive_directory_iterator(source_.path / "layer2/cube")) {
        if (entry.path().filename().string().find(".mesh.json") != std::string::npos) {
            mesh = entry.path();
        }
    }
    ASSERT_FALSE(mesh.empty());
    nlohmann::json json = readJson(mesh);
    json["id"] = "tests/box/meshes/lid";
    writeJson(mesh, json);
    auto twice = cookModels();
    ASSERT_FALSE(twice);
    EXPECT_NE(twice.unwrap_err().find("is written by both"), std::string::npos) << twice.unwrap_err();
}

} // namespace
} // namespace vernon

#include "env.h"
#include "model/import/importer.h"
#include "model/mesh_document.h"
#include "model/model_artifact.h"
#include "model/model_asset_providers.h"
#include "model/model_import.h"
#include "model/prefab_cook.h"
#include "render/material/asset/material_provider.h"
#include "render/texture/asset/texture_asset.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <set>

namespace vernon {
namespace {

class TemporaryFolder {
public:
    TemporaryFolder() {
        static std::atomic<u64> counter{0};
        path = std::filesystem::temp_directory_path() /
               ("vernon_model_import_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
                "_" + std::to_string(counter++));
        std::filesystem::create_directories(path);
    }
    TemporaryFolder(const TemporaryFolder &) = delete;
    TemporaryFolder &operator=(const TemporaryFolder &) = delete;
    ~TemporaryFolder() { std::filesystem::remove_all(path); }

    std::filesystem::path path;
};

std::set<std::string> filesUnder(const std::filesystem::path &folder) {
    std::set<std::string> found;
    for (const auto &entry : std::filesystem::recursive_directory_iterator(folder)) {
        if (entry.is_regular_file()) {
            found.insert(entry.path().lexically_relative(folder).generic_string());
        }
    }
    return found;
}

std::string encoded(const MeshAsset &mesh) {
    BinarySerializer out;
    encode(out, mesh).expect("a cooked mesh encodes");
    return out.str();
}

class ModelImportTest : public ::testing::Test {
protected:
    void SetUp() override {
        asset::AssetServiceConfig config;
        ASSERT_TRUE(render::material::addMaterialAssetProviders(config));
        ASSERT_TRUE(addSceneAssetProviders(config));
        config.mounts = {vernon_base_dir + "assets/builtin/"};
        auto initialized = asset::AssetService::init(std::move(config));
        ASSERT_TRUE(initialized) << initialized.unwrap_err();
    }
    void TearDown() override { asset::AssetService::destroy(); }

    ImportedScene scene(const std::string &model) const {
        auto imported = importFile(vernon_base_dir + model);
        EXPECT_TRUE(imported) << imported.unwrap_err();
        return imported ? std::move(imported).unwrap() : ImportedScene{};
    }

    TemporaryFolder root_;
    const ImportProvenance provenance_{"model.gltf", 7, "gltf", {}};
};

TEST_F(ModelImportTest, LayerTwoCooksToWhatTheDirectCookMakes) {
    for (const char *model :
         {"assets/tests/models/gltf/cube/cube2.gltf", "assets/tests/models/gltf/simple_skin/scene.gltf",
          "assets/builtin/models/obj/marry/Marry.obj", "assets/builtin/models/gltf/ball/ball.gltf",
          "assets/third_party/KayKit_Adventurers/Characters/gltf/Knight.glb"}) {
        if (!std::filesystem::exists(vernon_base_dir + model)) {
            continue;
        }
        SCOPED_TRACE(model);
        const ImportedScene imported = scene(model);
        const asset::AssetId id("models/imported");
        const std::filesystem::path folder = root_.path / std::filesystem::path(model).stem();
        auto files = importScene(imported, id, folder, provenance_, false);
        ASSERT_TRUE(files) << files.unwrap_err();
        std::set<std::string> listed;
        for (const std::filesystem::path &file : files.unwrap().files) {
            listed.insert(file.generic_string());
        }
        EXPECT_EQ(listed, filesUnder(folder));
        EXPECT_FALSE(std::filesystem::exists(folder.string() + ".importing"));

        // The prefab is what the direct cook places, its materials the ids the imported instances have.
        std::vector<asset::AssetId> material_ids;
        for (const std::string &file : listed) {
            if (file.rfind("materials/", 0) == 0 && file.find("masked/") == std::string::npos) {
                material_ids.push_back(
                    asset::readDocument(folder / file)
                        .and_then([](const nlohmann::json &json) { return asset::parseAssetId(json, "id"); })
                        .expect("an instance names its id"));
            }
        }
        auto prefab = PrefabDocument::read(folder / "imported.prefab.json");
        ASSERT_TRUE(prefab) << prefab.unwrap_err();
        const nlohmann::json written = asset::readDocument(folder / "imported.prefab.json").expect("readable");
        EXPECT_EQ(written.at("import").at("importer"), "gltf");
        auto direct = splitScene(imported, id, [&] {
            // The direct cook names materials in scene order, as import's leaves do.
            std::vector<asset::AssetId> ids;
            LeafNames leaves;
            for (const ImportedMaterial &material : imported.materials) {
                ids.emplace_back(id.string() + "/materials/" + leaves.take(material.name, "material"));
            }
            return ids;
        }());
        ASSERT_TRUE(direct) << direct.unwrap_err();
        nlohmann::json without_import = written;
        without_import.erase("import");
        EXPECT_EQ(without_import, nlohmann::json(prefabJson(id, direct.unwrap().prefab).expect("writes")));

        // Every mesh cooks from its document and source to the bytes the direct cook writes.
        ASSERT_FALSE(direct.unwrap().meshes.empty());
        for (const auto &[mesh_id, mesh] : direct.unwrap().meshes) {
            const std::filesystem::path document_path =
                folder / (mesh_id.string().substr(id.string().size() + 1) + std::string(mesh_document_suffix));
            auto document = asset::readDocument(document_path).and_then(MeshDocument::parse);
            ASSERT_TRUE(document) << document_path.string() << ": " << document.unwrap_err();
            auto source = readSource<SourceMesh>(document_path.parent_path() / document.unwrap().source);
            ASSERT_TRUE(source) << source.unwrap_err();
            auto cooked = cookMesh(document.unwrap(), source.unwrap());
            ASSERT_TRUE(cooked) << cooked.unwrap_err();
            EXPECT_EQ(encoded(cooked.unwrap()), encoded(mesh)) << mesh_id.string();
        }
    }
}

TEST_F(ModelImportTest, TexturesAreImagesBesideTheirManifests) {
    const std::filesystem::path folder = root_.path / "marry";
    auto files = importScene(scene("assets/builtin/models/obj/marry/Marry.obj"), asset::AssetId("models/marry"), folder,
                             provenance_, false);
    ASSERT_TRUE(files) << files.unwrap_err();
    usize textures = 0;
    for (const std::string &file : filesUnder(folder)) {
        if (file.size() > 13 && file.compare(file.size() - 13, 13, ".texture.json") == 0) {
            ++textures;
            auto descriptor = render::parseTextureManifest(folder / file, folder);
            ASSERT_TRUE(descriptor) << descriptor.unwrap_err();
            EXPECT_EQ(descriptor.unwrap().id.rfind("models/marry/textures/", 0), 0U) << descriptor.unwrap().id;
        }
    }
    EXPECT_GT(textures, 0U);
}

TEST_F(ModelImportTest, ImportsIntoANewFolderOnly) {
    const ImportedScene cube = scene("assets/tests/models/gltf/cube/cube2.gltf");
    const std::filesystem::path folder = root_.path / "cube";
    ASSERT_TRUE(importScene(cube, asset::AssetId("models/cube"), folder, provenance_, false));
    std::filesystem::create_directories(folder / "edits");
    auto again = importScene(cube, asset::AssetId("models/cube"), folder, provenance_, false);
    ASSERT_FALSE(again);
    EXPECT_NE(again.unwrap_err().find("exists"), std::string::npos) << again.unwrap_err();
    EXPECT_TRUE(std::filesystem::exists(folder / "edits"));

    // Replacing deletes the folder, edits and all.
    auto replaced = importScene(cube, asset::AssetId("models/cube"), folder, provenance_, true);
    ASSERT_TRUE(replaced) << replaced.unwrap_err();
    EXPECT_FALSE(std::filesystem::exists(folder / "edits"));
}

TEST_F(ModelImportTest, AFailedImportLeavesNothing) {
    ImportedScene broken = scene("assets/tests/models/gltf/cube/cube2.gltf");
    ASSERT_FALSE(broken.materials.empty());
    broken.materials.front().maps.base_color =
        ImportedTexture::file(root_.path / "missing.png", render::TextureContent::Color);
    const std::filesystem::path folder = root_.path / "broken";
    EXPECT_FALSE(importScene(broken, asset::AssetId("models/broken"), folder, provenance_, false));
    EXPECT_FALSE(std::filesystem::exists(folder));
    EXPECT_FALSE(std::filesystem::exists(root_.path / "broken.importing"));
}

} // namespace
} // namespace vernon

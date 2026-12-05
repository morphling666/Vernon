#include "api/c_values.h"
#include "api/prefab_instance.h"
#include "api/scene_batch.h"
#include "api/scene_file.h"
#include "app/asset_bootstrap.h"
#include "env.h"
#include "model/import/imported_scene.h"
#include "model/model_asset_providers.h"
#include "physics/articulation.h"
#include "physics/physics_assets.h"
#include "physics/physics_components.h"
#include "render/material/asset/material_provider.h"
#include "scene/render_components.h"
#include "world/name.h"
#include "world/owned_by.h"
#include "world/transform_hierarchy.h"

#include <gtest/gtest.h>

#include <cctype>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <unordered_map>

namespace vernon::api {
namespace {

const std::string skin_model = vernon_base_dir + "assets/tests/models/gltf/simple_skin/scene.gltf";
const std::string cartpole_asset = "robots/cartpole";
const std::string ground_asset = "robots/littledog_ground";

SpaceTransform translation(f64 x, f64 y, f64 z) {
    VernonEngineTransform transform{};
    transform.kind = VernonEngineTransformKind_rigid;
    toC(Eigen::Matrix3d::Identity().eval(), transform.rotation);
    toC(Eigen::Vector3d(x, y, z), transform.translation);
    return fromC(transform).unwrap();
}

Eigen::Vector3d translationOf(const SpaceTransform &transform) { return fromC(toC(transform).translation); }

std::string replaced(std::string text, const std::string &from, const std::string &to) {
    const usize at = text.find(from);
    EXPECT_NE(at, std::string::npos) << from;
    return at == std::string::npos ? text : text.replace(at, from.size(), to);
}

class PrefabInstanceTest : public ::testing::Test {
protected:
    void SetUp() override {
        asset::AssetServiceConfig config;
        ASSERT_TRUE(render::material::addMaterialAssetProviders(config));
        ASSERT_TRUE(addSceneAssetProviders(config));
        ASSERT_TRUE(physics::addPhysicsAssetProviders(config));
        config.mounts = engineBuiltinAssetRoots();
        auto initialized = asset::AssetService::init(std::move(config));
        ASSERT_TRUE(initialized) << initialized.unwrap_err();
    }
    void TearDown() override { asset::AssetService::destroy(); }

    static std::unique_ptr<world::World> newWorld() {
        auto world = std::make_unique<world::World>();
        world->addDerivation<TransformHierarchy>();
        return world;
    }

    /// An instance of `source` with id `id`, at `place` in `parent`'s space, and its parts.
    static std::pair<world::Entity, std::map<std::string, world::Entity>>
    instance(world::World &world, world::StableId id, PrefabInstance source,
             SpaceTransform place = translation(0, 0, 0), world::Entity parent = world::Entity{}) {
        const world::Entity entity = world.create(id).unwrap();
        world.set(entity, ParentFromLocal{parent, place}).unwrap();
        world.set(entity, std::move(source)).unwrap();
        auto parts = spawnInstance(world, entity);
        EXPECT_TRUE(parts) << parts.unwrap_err();
        return {entity, parts ? parts.unwrap() : std::map<std::string, world::Entity>{}};
    }

    /// Checks that each of `parts` sits in `loaded` where it does in `world`.
    static void expectPlaced(const world::World &world, const world::World &loaded,
                             const std::map<std::string, world::Entity> &parts) {
        for (const auto &[path, part] : parts) {
            auto before = world.get<WorldFromLocal>(part);
            auto after = loaded.get<WorldFromLocal>(*loaded.find(*world.id(part)));
            ASSERT_EQ(bool(before), bool(after)) << path;
            if (before) {
                EXPECT_TRUE(translationOf(before->get().transform).isApprox(translationOf(after->get().transform)))
                    << path;
            }
        }
    }
    static std::string saved(const world::World &world) {
        auto text = saveScene(world);
        EXPECT_TRUE(text) << text.unwrap_err();
        return text ? text.unwrap() : std::string{};
    }

    static std::unique_ptr<world::World> loaded(std::string_view text) {
        auto world = newWorld();
        auto read = loadScene(*world, text);
        EXPECT_TRUE(read) << read.unwrap_err();
        return world;
    }

    static std::string loadError(std::string_view text) {
        auto world = newWorld();
        auto read = loadScene(*world, text);
        return read ? std::string("loaded") : read.unwrap_err();
    }
};

TEST_F(PrefabInstanceTest, PartIdsFollowTheInstanceIdAndThePartPath) {
    auto left = newWorld();
    auto right = newWorld();
    const auto [left_instance, left_parts] = instance(*left, 40, {{}, skin_model, false});
    const auto [right_instance, right_parts] = instance(*right, 40, {{}, skin_model, false});
    ASSERT_FALSE(left_parts.empty());
    ASSERT_EQ(left_parts.size(), right_parts.size());
    for (const auto &[path, part] : left_parts) {
        ASSERT_EQ(right_parts.count(path), 1U) << path;
        EXPECT_EQ(*left->id(part), partId(40, path));
        EXPECT_EQ(*right->id(right_parts.at(path)), partId(40, path));
        EXPECT_EQ(left->get<PrefabPart>(part)->get().instance, left_instance);
    }
    EXPECT_NE(partId(40, left_parts.begin()->first), partId(41, left_parts.begin()->first));
    usize records = 0;
    for (const auto &[path, part] : left_parts) {
        if (auto renderer = left->get<MeshRenderer>(part)) {
            EXPECT_EQ(left_parts.at(path + ":mesh"), renderer->get().mesh) << path;
            ++records;
        }
    }
    EXPECT_GT(records, 0U);
    EXPECT_FALSE(spawnInstance(*left, left->create()));
}

TEST_F(PrefabInstanceTest, ASceneFileNamesAnInstancesFileRelativeToItsDirectory) {
    auto world = newWorld();
    // A drive letter cased unlike the scene file's still names the same place.
    std::string model = skin_model;
    if (model.size() > 1 && model[1] == ':') {
        model[0] = static_cast<char>(std::tolower(static_cast<unsigned char>(model[0])));
    }
    const auto [entity, parts] = instance(*world, 40, {{}, model, false});
    const std::filesystem::path directory = std::filesystem::path(vernon_base_dir) / "windows_build" / "scene_paths";
    std::filesystem::create_directories(directory);
    const std::filesystem::path file = directory / "relative.scene.json";
    auto written = writeSceneFile(*world, file);
    ASSERT_TRUE(written) << written.unwrap_err();
    std::ostringstream text;
    text << std::ifstream(file, std::ios::binary).rdbuf();
    const std::string relative = "../../assets/tests/models/gltf/simple_skin/scene.gltf";
    EXPECT_NE(text.str().find("\"path\": \"" + relative + "\""), std::string::npos) << text.str();
    EXPECT_EQ(world->get<PrefabInstance>(entity)->get().path, model) << "saving leaves the world as it is";

    auto again = newWorld();
    auto read = readSceneFile(*again, file);
    ASSERT_TRUE(read) << read.unwrap_err();
    const world::Entity loaded_instance = *again->find(40);
    EXPECT_EQ(std::filesystem::path(again->get<PrefabInstance>(loaded_instance)->get().path),
              std::filesystem::path(skin_model).lexically_normal());
    expectPlaced(*world, *again, parts);
    std::filesystem::remove(file);
}

TEST_F(PrefabInstanceTest, AnUneditedInstanceSavesOnlyItselfAndLoadsItsParts) {
    auto world = newWorld();
    const auto [entity, parts] = instance(*world, 40, {{}, skin_model, false}, translation(1, 2, 3));
    const std::string text = saved(*world);
    EXPECT_EQ(text.find("\"parts\""), std::string::npos) << text;
    EXPECT_EQ(text.find("\"id\": " + std::to_string(*world->id(parts.begin()->second))), std::string::npos) << text;

    auto again = loaded(text);
    for (const auto &[path, part] : parts) {
        auto found = again->find(*world->id(part));
        ASSERT_TRUE(found) << path;
        EXPECT_EQ(again->get<PrefabPart>(*found)->get().path, path);
    }
    EXPECT_EQ(saved(*again), text);
}

TEST_F(PrefabInstanceTest, EditsToPartsAndReferencesToThemRoundTrip) {
    auto world = newWorld();
    const auto [entity, parts] = instance(*world, 40, {{}, skin_model, false});
    ASSERT_GE(parts.size(), 3U);
    auto part = parts.begin();
    const world::Entity renamed = (part++)->second;
    const world::Entity moved = (part++)->second;
    const world::Entity destroyed = std::prev(parts.end())->second;
    ASSERT_TRUE(world->set(renamed, world::Name{"renamed"}));
    ASSERT_TRUE(world->set(moved, ParentFromLocal{entity, translation(0, 4, 0)}));
    ASSERT_TRUE(world->set(moved, CameraLens{0.5, 0.1, 100}));
    const world::StableId destroyed_id = *world->id(destroyed);
    ASSERT_TRUE(world->destroy(destroyed));
    const world::Entity camera = world->create(5).unwrap();
    ASSERT_TRUE(world->set(camera, world::OwnedBy{moved}));
    world::Entity drawn;
    for (const auto &[path, part] : parts) {
        if (world->has<MeshRenderer>(part)) {
            drawn = part;
        }
    }
    ASSERT_TRUE(drawn.valid());
    MeshRenderer renderer = world->get<MeshRenderer>(drawn)->get();
    renderer.materials[7] = camera;
    ASSERT_TRUE(world->set(drawn, renderer));
    ASSERT_TRUE(world->set(drawn, MeshInstances{{translation(1, 0, 0), translation(2, 0, 0)}}));

    const std::string text = saved(*world);
    EXPECT_NE(text.find("\"parts\""), std::string::npos) << text;
    auto again = loaded(text);
    const world::Entity loaded_renamed = *again->find(*world->id(renamed));
    const world::Entity loaded_moved = *again->find(*world->id(moved));
    EXPECT_EQ(again->get<world::Name>(loaded_renamed)->get().value, "renamed");
    EXPECT_EQ(again->get<ParentFromLocal>(loaded_moved)->get().parent, *again->find(40));
    EXPECT_TRUE(
        translationOf(again->get<WorldFromLocal>(loaded_moved)->get().transform).isApprox(Eigen::Vector3d(0, 4, 0)));
    EXPECT_DOUBLE_EQ(again->get<CameraLens>(loaded_moved)->get().vertical_fov, 0.5);
    EXPECT_FALSE(again->find(destroyed_id));
    EXPECT_EQ(again->get<world::OwnedBy>(*again->find(5))->get().owner, loaded_moved);
    const world::Entity loaded_drawn = *again->find(*world->id(drawn));
    EXPECT_EQ(again->get<MeshRenderer>(loaded_drawn)->get().materials.at(7), *again->find(5));
    EXPECT_EQ(again->get<MeshRenderer>(loaded_drawn)->get().mesh, *again->find(*world->id(renderer.mesh)));
    EXPECT_EQ(again->get<MeshInstances>(loaded_drawn)->get().transforms.size(), 2U);
    EXPECT_EQ(saved(*again), text);
}

TEST_F(PrefabInstanceTest, AnEditOfAPartThePrefabLacksIsALoadError) {
    auto world = newWorld();
    const auto [entity, parts] = instance(*world, 40, {{}, skin_model, false});
    const world::Entity part = parts.begin()->second;
    ASSERT_TRUE(world->set(part, world::Name{"renamed"}));
    const std::string text = saved(*world);
    const std::string path = parts.begin()->first;
    EXPECT_EQ(loadError(replaced(text, "\"" + path + "\": {", "\"" + path + "_gone\": {")),
              "entity 40: parts: its prefab has no part \"" + path + "_gone\"");
    EXPECT_EQ(loadError(replaced(text, "\"vernon:PrefabInstance\"", "\"vernon:CameraLens\"")),
              "entity 40: parts: only a prefab instance has parts");
}

TEST_F(PrefabInstanceTest, AnInstancePlacedInAnotherInstancesPartLoadsAfterIt) {
    auto world = newWorld();
    const auto [outer, outer_parts] = instance(*world, 90, {{}, skin_model, false}, translation(0, 0, 2));
    const world::Entity seat = outer_parts.begin()->second;
    const auto [inner, inner_parts] = instance(*world, 30, {cartpole_asset, {}, false}, translation(1, 0, 0), seat);
    ASSERT_TRUE(world->get<WorldFromLocal>(inner));
    ASSERT_TRUE(translationOf(world->get<WorldFromLocal>(inner)->get().transform).isApprox(Eigen::Vector3d(1, 0, 2)));

    const std::string text = saved(*world);
    auto again = loaded(text);
    const world::Entity loaded_inner = *again->find(30);
    EXPECT_EQ(again->get<ParentFromLocal>(loaded_inner)->get().parent, *again->find(*world->id(seat)));
    EXPECT_EQ(again->get<PrefabPart>(*again->find(*world->id(inner_parts.begin()->second)))->get().instance,
              loaded_inner);
    expectPlaced(*world, *again, inner_parts);
    EXPECT_EQ(saved(*again), text);
}

TEST_F(PrefabInstanceTest, ARobotInstanceSpawnsSimulatedWhereItsInstanceIs) {
    auto world = newWorld();
    const auto [entity, parts] = instance(*world, 40, {cartpole_asset, {}, false}, translation(0, 3, 0));
    ASSERT_FALSE(parts.empty());
    const std::string text = saved(*world);
    EXPECT_EQ(text.find("\"parts\""), std::string::npos) << text;
    auto again = loaded(text);
    expectPlaced(*world, *again, parts);
    EXPECT_EQ(saved(*again), text);
}

TEST_F(PrefabInstanceTest, RawRobotPathsAreRejectedAtRuntime) {
    const auto urdf = prefabOf({{}, "assets/builtin/robotics/urdf/cartpole/cartpole.urdf", false});
    ASSERT_FALSE(urdf);
    EXPECT_NE(urdf.unwrap_err().find("engine.assets import"), std::string::npos) << urdf.unwrap_err();

    const auto mjcf = prefabOf({{}, "assets/builtin/robotics/mjcf/unitree_go2/go2.xml", false});
    ASSERT_FALSE(mjcf);
    EXPECT_NE(mjcf.unwrap_err().find("engine.assets import"), std::string::npos) << mjcf.unwrap_err();
}

TEST_F(PrefabInstanceTest, ABatchLoadsWhatSimulatesOncePerWorldAndTheRestOnce) {
    auto world = newWorld();
    const auto [robot, parts] = instance(*world, 40, {cartpole_asset, {}, false}, translation(0, 3, 0));
    ASSERT_FALSE(parts.empty());
    const world::Entity light = world->create(7).unwrap();
    ASSERT_TRUE(world->set(light, world::Name{"light"}));
    // A copy's reference to an entity it shares resolves to that entity.
    const world::Entity marker = world->create(8).unwrap();
    ASSERT_TRUE(world->set(marker, ParentFromLocal{robot, translation(0, 0, 1)}));
    ASSERT_TRUE(world->set(marker, world::OwnedBy{light}));
    ASSERT_TRUE(world->set(parts.begin()->second, world::Name{"renamed"}));
    const std::string text = saved(*world);

    auto batched = newWorld();
    auto read = loadSceneBatch(*batched, text, {}, 3);
    ASSERT_TRUE(read) << read.unwrap_err();
    const SceneBatch &batch = read.unwrap();
    ASSERT_EQ(batch.shared, std::vector<world::Entity>{*batched->find(7)});
    ASSERT_EQ(batch.worlds.size(), 3U);
    const auto top = [&](world::Entity entity) {
        for (;;) {
            if (const auto part = batched->get<PrefabPart>(entity)) {
                entity = part->get().instance;
                continue;
            }
            const auto parent = batched->get<ParentFromLocal>(entity);
            if (!parent || !parent->get().parent.valid()) {
                return entity;
            }
            entity = parent->get().parent;
        }
    };
    std::unordered_map<world::Entity, usize> renamed;
    batched->each<world::Name>([&](world::Entity entity, const world::Name &name) {
        if (name.value == "renamed") {
            ++renamed[top(entity)];
        }
    });
    std::unordered_map<world::Entity, usize> markers;
    batched->each<world::OwnedBy>([&](world::Entity entity, const world::OwnedBy &owned) {
        if (owned.owner == batch.shared[0]) {
            ++markers[top(entity)];
        }
    });
    std::unordered_map<world::Entity, usize> articulations;
    batched->each<physics::Articulation>([&](world::Entity entity, const physics::Articulation &articulation) {
        ++articulations[top(entity)];
        const u32 index = batched->get<physics::PhysicsWorld>(top(entity))->get().index;
        for (const world::Entity link : articulation.links) {
            ASSERT_TRUE(batched->get<physics::PhysicsWorld>(link));
            EXPECT_EQ(batched->get<physics::PhysicsWorld>(link)->get().index, index);
        }
    });
    for (u32 w = 0; w < 3; ++w) {
        ASSERT_EQ(batch.worlds[w].size(), 1U);
        const world::Entity root = batch.worlds[w][0];
        EXPECT_EQ(root == *batched->find(40), w == 0);
        EXPECT_EQ(batched->get<physics::PhysicsWorld>(root)->get().index, w);
        EXPECT_TRUE(
            translationOf(batched->get<WorldFromLocal>(root)->get().transform).isApprox(Eigen::Vector3d(0, 3, 0)));
        EXPECT_EQ(renamed[root], 1U) << w;
        EXPECT_EQ(markers[root], 1U) << w;
        EXPECT_EQ(articulations[root], 1U) << w;
    }
    EXPECT_EQ(renamed.size(), 3U);
    EXPECT_EQ(markers.size(), 3U);
    EXPECT_EQ(articulations.size(), 3U);
}

TEST_F(PrefabInstanceTest, ARobotWeldedToTheWorldThroughoutIsStaticAndSharedByABatch) {
    auto world = newWorld();
    const auto [entity, parts] = instance(*world, 50, {ground_asset, {}, false}, translation(0, 0, 0));
    ASSERT_FALSE(parts.empty());
    usize colliders = 0;
    world->each<physics::Collider>([&](world::Entity part, const physics::Collider &) {
        ++colliders;
        EXPECT_FALSE(world->get<physics::BodyInertia>(part));
    });
    EXPECT_EQ(colliders, 1U);
    world->each<physics::Articulation>([&](world::Entity, const physics::Articulation &) { ADD_FAILURE(); });

    instance(*world, 40, {cartpole_asset, {}, false}, translation(0, 3, 0));
    auto batched = newWorld();
    auto read = loadSceneBatch(*batched, saved(*world), {}, 3);
    ASSERT_TRUE(read) << read.unwrap_err();
    EXPECT_EQ(read.unwrap().shared, std::vector<world::Entity>{*batched->find(50)});
    for (const std::vector<world::Entity> &roots : read.unwrap().worlds) {
        EXPECT_EQ(roots.size(), 1U);
    }
}

TEST_F(PrefabInstanceTest, TheDemoScenesPlaceTheCookedBuiltinDeformablePrefabs) {
    using physics::SimulationMesh;
    const std::filesystem::path scenes = std::filesystem::path(vernon_base_dir) / "assets/builtin/physics/scenes";
    // Each demo's deformable kind and attachment count.
    const std::map<std::string, std::pair<SimulationMesh, usize>> demos{
        {"hammock", {SimulationMesh::Triangles, 4}},
        {"strip_curtain", {SimulationMesh::Triangles, 1}},
        {"jelly_cube", {SimulationMesh::Tets, 0}},
        {"cable", {SimulationMesh::Polyline, 1}},
        {"curtain", {SimulationMesh::Triangles, 1}}};
    for (const auto &[demo, expected] : demos) {
        auto world = newWorld();
        auto read = readSceneFile(*world, scenes / (demo + ".scene.json"));
        ASSERT_TRUE(read) << demo << ": " << read.unwrap_err();
        std::vector<world::Entity> deformables;
        world->each<physics::Deformable>([&](world::Entity entity, const physics::Deformable &deformable) {
            EXPECT_EQ(deformable.kind, expected.first) << demo;
            EXPECT_EQ(deformable.material.string().rfind("physics/materials/", 0), 0U) << demo;
            deformables.push_back(entity);
        });
        ASSERT_EQ(deformables.size(), 1U) << demo;
        auto held = world->get<physics::DeformableAttachments>(deformables[0]);
        EXPECT_EQ(held ? held->get().attachments.size() : 0U, expected.second) << demo;
    }

    auto world = newWorld();
    ASSERT_TRUE(readSceneFile(*world, scenes / "hammock.scene.json"));
    std::map<std::string, f64> masses;
    world->each<physics::BodyInertia, world::Name>([&](world::Entity, const physics::BodyInertia &body,
                                                       const world::Name &name) { masses[name.value] = body.mass; });
    ASSERT_EQ(masses.size(), 2U);
    EXPECT_NEAR(masses.at("box"), 0.2, 1e-6);
    EXPECT_NEAR(masses.at("ball"), 0.1, 1e-6);
}

} // namespace
} // namespace vernon::api

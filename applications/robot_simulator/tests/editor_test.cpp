#include "editor.h"

#include "api/scene_file.h"
#include "env.h"
#include "model/prefab_instance.h"
#include "model/procedural_mesh.h"
#include "physics/articulation.h"
#include "physics/physics_components.h"
#include "terrain/planet_terrain.h"
#include "world/name.h"
#include "world/owned_by.h"
#include "world/transient.h"

#include "imgui_internal.h"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon {
namespace {

const std::string model_prefab = "models/marry";
const std::string robot_prefab = "robots/cartpole";
const std::string raw_cartpole_urdf = vernon_base_dir + "assets/builtin/robotics/urdf/cartpole/cartpole.urdf";

/// The editor application, stepped a frame at a time with the view's messages published into its world.
class EditorTest : public ::testing::Test {
protected:
    void SetUp() override {
        // ctest runs the tests as processes in parallel, so each has a directory of its own.
        directory_ = std::filesystem::temp_directory_path() / "vernon_editor_test" /
                     testing::UnitTest::GetInstance()->current_test_info()->name();
        std::error_code error;
        std::filesystem::remove_all(directory_, error);
        ASSERT_TRUE(std::filesystem::create_directories(directory_, error)) << error.message();
        ApplicationConfig config = RobotSim::defaultConfig();
        config.window->vsync = false;
        config.fixed_frame_step = Duration{1.0 / 60.0};
        editor_ = std::make_unique<RobotSim>(std::move(config));
        // Parallel tests' windows take the desktop's focus from one another, and ImGui releases every held key when
        // its window loses focus, so a key a test holds would let go midway.
        ImGui::GetIO().ConfigDebugIgnoreFocusLoss = true;
    }

    void TearDown() override {
        editor_.reset();
        std::error_code error;
        std::filesystem::remove_all(directory_, error);
    }

    world::World &world() { return editor_->world(); }

    void step(int frames = 1) {
        for (int frame = 0; frame < frames; ++frame) {
            auto updated = editor_->update();
            ASSERT_TRUE(updated) << updated.unwrap_err();
        }
    }

    template <typename Message> void publish(Message message) { world().publish(std::move(message)); }

    EditorState state() {
        Option<EditorState> found;
        world().each<EditorState>([&](world::Entity, const EditorState &state) { found = state; });
        EXPECT_TRUE(found);
        return found.value_or(EditorState{});
    }

    template <typename T> std::vector<world::Entity> with() {
        std::vector<world::Entity> entities;
        world().each<T>([&](world::Entity entity, const T &) { entities.push_back(entity); });
        return entities;
    }

    static std::string read(const std::filesystem::path &file) {
        std::ostringstream text;
        text << std::ifstream(file, std::ios::binary).rdbuf();
        return text.str();
    }

    /// How many of the scene file's entities hold a `ProceduralMesh`, loading it into a world of its own.
    static usize shapesIn(const std::filesystem::path &file) {
        world::World loaded;
        loaded.addDerivation<TransformHierarchy>();
        auto read = api::readSceneFile(loaded, file);
        EXPECT_TRUE(read) << read.unwrap_err();
        usize shapes = 0;
        loaded.each<ProceduralMesh>([&](world::Entity, const ProceduralMesh &) { ++shapes; });
        return shapes;
    }

    static bool windowShows(const char *title) {
        const ImGuiWindow *window = ImGui::FindWindowByName(title);
        return window != nullptr && window->Active;
    }

    std::filesystem::path directory_;
    std::unique_ptr<RobotSim> editor_;
};

TEST_F(EditorTest, ASpawnedCookedModelOrRobotIsAPrefabInstanceOfItsParts) {
    editor_->spawnPrefab(model_prefab);
    editor_->spawnPrefab(robot_prefab);
    // Raw authoring files are not spawned directly by the editor.
    editor_->open(raw_cartpole_urdf);
    step();

    std::map<std::string, world::Entity> instances;
    for (const world::Entity entity : with<PrefabInstance>()) {
        const PrefabInstance &prefab = world().get<PrefabInstance>(entity)->get();
        EXPECT_TRUE(prefab.path.empty()) << prefab.path;
        instances.emplace(prefab.asset, entity);
    }
    ASSERT_EQ(instances.size(), 2U);
    ASSERT_EQ(instances.count(model_prefab), 1U);
    ASSERT_EQ(instances.count(robot_prefab), 1U);
    std::unordered_map<world::Entity, usize> parts;
    bool articulated = false;
    for (const world::Entity part : with<PrefabPart>()) {
        const world::Entity instance = world().get<PrefabPart>(part)->get().instance;
        ++parts[instance];
        articulated =
            articulated || (instance == instances.at(robot_prefab) && world().has<physics::Articulation>(part));
    }
    EXPECT_GT(parts[instances.at(model_prefab)], 0U);
    EXPECT_GT(parts[instances.at(robot_prefab)], 0U);
    EXPECT_TRUE(articulated) << "a cooked robot prefab instance is simulated";
}

TEST_F(EditorTest, SaveAsWritesTheSceneToTheTypedPathWhichSaveThenRewrites) {
    publish(CreateShape{proceduralMesh(MeshShape::Box)});
    publish(SaveSceneAs{});
    step(2);
    ASSERT_TRUE(state().saving_as);
    EXPECT_EQ(*state().saving_as, "scenes/untitled.scene.json");
    EXPECT_TRUE(windowShows("Save Scene As"));

    const std::filesystem::path file = directory_ / "sub" / "shapes.scene.json";
    publish(SaveAsEdited{file.string()});
    publish(CloseSaveAs{true});
    step(2);
    EXPECT_FALSE(state().saving_as);
    EXPECT_FALSE(windowShows("Save Scene As"));
    ASSERT_TRUE(state().scene_file);
    EXPECT_EQ(std::filesystem::path(*state().scene_file), file.lexically_normal());
    EXPECT_EQ(shapesIn(file), 1U);

    publish(CreateShape{proceduralMesh(MeshShape::Sphere)});
    publish(SaveScene{});
    step();
    EXPECT_FALSE(state().saving_as) << "a scene with a file saves without asking";
    EXPECT_EQ(shapesIn(file), 2U);
}

TEST_F(EditorTest, SavingWithoutAFileAsksForOneAndCancellingSavesNothing) {
    publish(SaveScene{});
    step();
    ASSERT_TRUE(state().saving_as);
    EXPECT_EQ(*state().saving_as, "scenes/untitled.scene.json");

    publish(CloseSaveAs{false});
    step();
    EXPECT_FALSE(state().saving_as);
    EXPECT_FALSE(state().scene_file);
}

TEST_F(EditorTest, AFailedSaveKeepsTheWindowOpenForAnotherPath) {
    const std::filesystem::path blocker = directory_ / "a_file";
    std::ofstream(blocker) << "not a directory\n";
    publish(SaveSceneAs{});
    publish(SaveAsEdited{(blocker / "scene.scene.json").string()});
    publish(CloseSaveAs{true});
    step();
    ASSERT_TRUE(state().saving_as);
    EXPECT_FALSE(state().scene_file);

    const std::filesystem::path file = directory_ / "scene.scene.json";
    publish(SaveAsEdited{file.string()});
    publish(CloseSaveAs{true});
    step();
    EXPECT_FALSE(state().saving_as);
    EXPECT_TRUE(std::filesystem::exists(file));
}

TEST_F(EditorTest, OpeningASceneReplacesTheSavedEntitiesAndKeepsTheTransientOnes) {
    publish(OpenDemo{});
    publish(CreateShape{proceduralMesh(MeshShape::Box)});
    const std::filesystem::path file = directory_ / "demo.scene.json";
    publish(SaveSceneAs{});
    publish(SaveAsEdited{file.string()});
    publish(CloseSaveAs{true});
    step();
    const std::string text = read(file);
    EXPECT_NE(text.find("\"sun\""), std::string::npos) << text;
    for (const char *transient : {"\"ground\"", "\"camera\"", "\"plane\""}) {
        EXPECT_EQ(text.find(transient), std::string::npos) << transient << " is transient\n" << text;
    }
    const std::vector<world::Entity> shapes = with<ProceduralMesh>();
    ASSERT_EQ(shapes.size(), 1U);
    const world::StableId box = *world().id(shapes.front());
    const usize transients = with<world::Transient>().size();

    publish(CreateShape{proceduralMesh(MeshShape::Sphere)});
    publish(CreateShape{proceduralMesh(MeshShape::Torus)});
    step();
    ASSERT_EQ(with<ProceduralMesh>().size(), 3U);
    editor_->open(file.string());
    step();
    const std::vector<world::Entity> reopened = with<ProceduralMesh>();
    ASSERT_EQ(reopened.size(), 1U);
    EXPECT_EQ(*world().id(reopened.front()), box);
    EXPECT_EQ(with<world::Transient>().size(), transients) << "the demo, the camera and the editor stay";
    EXPECT_EQ(with<Sunlight>().size(), 1U) << "the sun is the file's";
    ASSERT_TRUE(state().scene_file);
    EXPECT_EQ(*state().scene_file, file.string());
    step(3);
}

TEST_F(EditorTest, ATerrainDrawsAroundTheCameraAndItsSceneSavesOnlyWhereItsTilesAre) {
    const auto drawnOf = [&](world::Entity terrain) {
        std::vector<world::Entity> roots;
        world().each<world::OwnedBy>([&](world::Entity entity, const world::OwnedBy &owned) {
            if (owned.owner == terrain && world().has<world::Transient>(entity)) {
                roots.push_back(entity);
            }
        });
        return roots;
    };
    const std::filesystem::path storage = directory_ / "terrain_data";
    publish(CreateTerrain{storage.string()});
    step();
    std::vector<world::Entity> terrains = with<LandscapeTerrain>();
    ASSERT_EQ(terrains.size(), 1U);
    const std::vector<world::Entity> roots = drawnOf(terrains.front());
    ASSERT_EQ(roots.size(), 1U) << "the terrain draws its tiles under it";
    usize tiles = 0;
    world().each<MeshRenderer>([&](world::Entity entity, const MeshRenderer &) {
        const auto owned = world().get<world::OwnedBy>(entity);
        tiles += owned && owned->get().owner == roots.front() ? 1 : 0;
    });
    EXPECT_GT(tiles, 0U);

    const std::filesystem::path file = directory_ / "terrain.scene.json";
    publish(SaveSceneAs{});
    publish(SaveAsEdited{file.string()});
    publish(CloseSaveAs{true});
    step();
    const std::string text = read(file);
    EXPECT_NE(text.find("\"storage\": \"terrain_data\""), std::string::npos) << text;
    EXPECT_NE(text.find("\"vernon:Landscape\""), std::string::npos) << text;
    EXPECT_EQ(text.find("\"landscape\""), std::string::npos) << "the tiles are saved\n" << text;

    editor_->open(file.string());
    step();
    terrains = with<LandscapeTerrain>();
    ASSERT_EQ(terrains.size(), 1U);
    EXPECT_EQ(drawnOf(terrains.front()).size(), 1U) << "the opened terrain draws again";

    ASSERT_TRUE(world().destroy(terrains.front()));
    step();
    EXPECT_TRUE(with<LandscapeTerrain>().empty());
}

TEST_F(EditorTest, TheFallingBodiesDemoDrawsEveryBodyAndSavesNone) {
    publish(OpenBodyDrop{});
    step();
    EXPECT_EQ(with<physics::RigidMotion>().size(), 72U);
    EXPECT_EQ(with<physics::PointMotion>().size(), 100U);
    EXPECT_EQ(with<physics::Articulation>().size(), 5U);
    // Each collider but the ground's draws a visual below it.
    usize colliders = 0;
    world().each<physics::Collider>([&](world::Entity, const physics::Collider &) { ++colliders; });
    EXPECT_EQ(with<MeshRenderer>().size(), colliders) << "the plane draws the ground, a visual each other collider";

    const std::filesystem::path file = directory_ / "drop.scene.json";
    publish(SaveSceneAs{});
    publish(SaveAsEdited{file.string()});
    publish(CloseSaveAs{true});
    step();
    const std::string text = read(file);
    for (const char *transient : {"\"falling bodies\"", "\"cube\"", "\"particle\"", "\"chain\"", "\"table\""}) {
        EXPECT_EQ(text.find(transient), std::string::npos) << transient << " is transient\n" << text;
    }

    editor_->simulate(true);
    step(240);
    EXPECT_EQ(with<physics::RigidMotion>().size(), 72U) << "the drop simulates and settles keeping every body";
}

TEST_F(EditorTest, ThePlanetDemoStandsLittleDogOnTheTerrainOnceItDrawsAndWalksItThere) {
    publish(OpenDemo{DemoGround::Planet});
    step();
    ASSERT_EQ(with<PlanetTerrain>().size(), 1U);
    for (int frame = 0; frame < 300 && with<robotics::LocomotionCommand>().empty(); ++frame) {
        step();
    }
    const std::vector<world::Entity> dogs = with<robotics::LocomotionCommand>();
    ASSERT_EQ(dogs.size(), 1U) << "the dog stands once the terrain has drawn";
    std::vector<world::Entity> patches;
    world().each<physics::Collider>([&](world::Entity entity, const physics::Collider &collider) {
        if (std::get_if<geometry::Heightmapf>(&collider.shape) != nullptr) {
            patches.push_back(entity);
        }
    });
    ASSERT_EQ(patches.size(), 1U) << "the dog stands on a patch of the terrain";
    EXPECT_TRUE(world().has<world::Transient>(patches.front()));
    const auto height = [&] {
        const f64 ground = utils::mapPoint(world().get<WorldFromLocal>(patches.front())->get().transform,
                                           Eigen::Vector3d::Zero().eval())
                               .z();
        return world().get<physics::Articulation>(dogs.front())->get().q(6) - ground;
    };
    const f64 standing = height();
    EXPECT_GT(standing, 0.1);

    editor_->simulate(true);
    // The view publishes a frame's input after the editor ran, which reads it the frame after.
    ImGui::GetIO().AddKeyEvent(ImGuiKey_2, true);
    step();
    ImGui::GetIO().AddKeyEvent(ImGuiKey_2, false);
    step();
    ASSERT_EQ(world().get<robotics::LocomotionCommand>(dogs.front())->get().gait, robotics::GaitKind::Trot);
    ImGui::GetIO().AddKeyEvent(ImGuiKey_W, true);
    step(90);
    ImGui::GetIO().AddKeyEvent(ImGuiKey_W, false);
    const physics::Articulation &walked = world().get<physics::Articulation>(dogs.front())->get();
    EXPECT_GT(walked.q(4), 0.2) << "W walks the dog forward, east";
    EXPECT_NEAR(height(), standing, 0.05) << "the dog keeps its height over the terrain";
}

TEST_F(EditorTest, ATransformEditPlacesTheEntityAndAZeroScaleLeavesIt) {
    publish(CreateShape{proceduralMesh(MeshShape::Box)});
    step();
    world::Entity shape;
    world().each<MeshRenderer>([&](world::Entity entity, const MeshRenderer &) { shape = entity; });
    ASSERT_TRUE(shape.valid());

    TransformFields fields;
    fields.translation = Eigen::Vector3d(1, 2, 3);
    publish(TransformEdited{shape, fields});
    step();
    const auto placed = [&] {
        return utils::mapPoint(world().get<WorldFromLocal>(shape)->get().transform, Eigen::Vector3d::Zero().eval());
    };
    EXPECT_TRUE(placed().isApprox(Eigen::Vector3d(1, 2, 3))) << placed().transpose();

    fields.translation = Eigen::Vector3d(4, 5, 6);
    fields.scale = Eigen::Vector3d::Zero();
    publish(TransformEdited{shape, fields});
    step();
    EXPECT_TRUE(placed().isApprox(Eigen::Vector3d(1, 2, 3))) << placed().transpose();
}

} // namespace
} // namespace vernon

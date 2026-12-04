#include "env.h"
#include "geometry/surface_mesh/shapes.h"
#include "model/deformable_mesh.h"
#include "model/model_asset_providers.h"
#include "model/prefab_cook.h"
#include "model/prefab_physics.h"
#include "physics/deformable_derivation.h"
#include "physics/physics_assets.h"
#include "render/material/asset/material_provider.h"
#include "render/scene/mesh_geometry.h"
#include "world/transform_hierarchy.h"

#include <nlohmann/json.hpp>

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <fstream>
#include <functional>
#include <set>

namespace vernon {
namespace {

class TemporaryRoot {
public:
    TemporaryRoot() {
        static std::atomic<u64> counter{0};
        const auto suffix = std::chrono::steady_clock::now().time_since_epoch().count();
        path = std::filesystem::temp_directory_path() /
               ("vernon_prefab_cook_" + std::to_string(suffix) + "_" + std::to_string(counter++));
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

nlohmann::json document(const std::string &id) { return {{"schema_version", 1}, {"type", "prefab"}, {"id", id}}; }

/// A 4 x 3 sheet held along its -y hem.
nlohmann::json hammock() {
    nlohmann::json json = document("tests/hammock");
    json["nodes"] = {{{"name", "frame"}}, {{"name", "sheet"}, {"parent", "frame"}, {"translation", {0, 0, 0.5}}}};
    json["deformables"] = {
        {{"name", "sheet"},
         {"node", "sheet"},
         {"material", "materials/canvas"},
         {"mesh", {{"grid", {{"size", {0.6, 0.4}}, {"cells", {4, 3}}, {"origin", {-0.3, -0.2, 0}}}}}},
         {"drag", 1.0},
         {"self_contact", true},
         {"surface", {{"materials", {{"0", "materials/red"}}}}}}};
    json["attachments"] = {{{"name", "hem"},
                            {"deformable", "sheet"},
                            {"low", {-0.3, -0.2, 0}},
                            {"high", {0.3, -0.2, 0}},
                            {"to", "frame"}}};
    return json;
}

class PrefabCookTest : public ::testing::Test {
protected:
    void SetUp() override { serve({vernon_base_dir + "assets/builtin/"}); }
    void TearDown() override { asset::AssetService::destroy(); }

    static void serve(std::vector<std::filesystem::path> mounts) {
        asset::AssetService::destroy();
        asset::AssetServiceConfig config;
        ASSERT_TRUE(render::material::addMaterialAssetProviders(config));
        ASSERT_TRUE(addSceneAssetProviders(config));
        ASSERT_TRUE(physics::addPhysicsAssetProviders(config));
        config.mounts = std::move(mounts);
        auto initialized = asset::AssetService::init(std::move(config));
        ASSERT_TRUE(initialized) << initialized.unwrap_err();
    }

    Result<CookSummary, std::string> cook(const TemporaryRoot &source, const TemporaryRoot &cooked) const {
        return cookAssets({source.path}, cooked.path, {prefabCookKind()});
    }

    template <typename T> T read(const TemporaryRoot &root, const std::string &file) const {
        return readArtifact<T>(root.path / file).expect("the cooked artifact reads");
    }

    TemporaryRoot source_;
    TemporaryRoot cooked_;
};

TEST_F(PrefabCookTest, AGeneratedClothCooksItsSheetItsTwoSidedSurfaceAndItsDerivation) {
    writeJson(source_.path / "hammock.prefab.json", hammock());
    auto cooked = cook(source_, cooked_);
    ASSERT_TRUE(cooked) << cooked.unwrap_err();
    const std::set<std::string> files = cooked_.files();
    for (const char *file :
         {"tests/hammock.cooked.vprefab", "tests/hammock/meshes/sheet.cooked.vmesh",
          "tests/hammock/meshes/sheet_surface.cooked.vmesh", "tests/hammock/derived/sheet.cooked.vderived"}) {
        EXPECT_EQ(files.count(file), 1U) << file;
    }

    const auto prefab = read<PrefabAsset>(cooked_, "tests/hammock.cooked.vprefab");
    ASSERT_EQ(prefab.deformables.size(), 1U);
    const PrefabAsset::Deformable &sheet = prefab.deformables[0];
    EXPECT_EQ(sheet.kind, PrefabAsset::SimulationMesh::Triangles);
    EXPECT_EQ(sheet.mesh.string(), "tests/hammock/meshes/sheet");
    EXPECT_EQ(sheet.derived.string(), "tests/hammock/derived/sheet");
    EXPECT_EQ(sheet.material.string(), "materials/canvas");
    EXPECT_EQ(sheet.drag, 1.0);
    EXPECT_TRUE(sheet.self_contact);
    ASSERT_EQ(prefab.nodes[1].renderers.size(), 1U);
    EXPECT_EQ(prefab.nodes[1].renderers[0].mesh.string(), "tests/hammock/meshes/sheet_surface");
    EXPECT_EQ(prefab.nodes[1].renderers[0].materials.at(0).string(), "materials/red");
    ASSERT_EQ(prefab.attachments.size(), 1U);
    EXPECT_TRUE(prefab.attachments[0].to && std::get<usize>(*prefab.attachments[0].to) == 0);

    geometry::SheetGrid grid;
    grid.size = Eigen::Vector2d(0.6, 0.4);
    grid.cells = {4, 3};
    grid.origin = Eigen::Vector3d(-0.3, -0.2, 0.0);
    const geometry::UvSurface expected = geometry::gridSheet(grid).unwrap();
    const auto derived = read<physics::DerivedDeformableAsset>(cooked_, "tests/hammock/derived/sheet.cooked.vderived");
    EXPECT_EQ(derived.derivation.particles, expected.positions.size());
    EXPECT_EQ(derived.derivation.triangles, expected.triangles);
    ASSERT_EQ(derived.embeddings.size(), 1U);
    const geometry::MeshEmbedding &embedding = derived.embeddings[0];
    ASSERT_EQ(embedding.pointCount(), 2 * expected.positions.size());
    for (usize v = 0; v < expected.positions.size(); ++v) {
        const auto particle = static_cast<i32>(v);
        EXPECT_EQ(embedding.corners[v], Eigen::Vector4i::Constant(particle));
        EXPECT_EQ(embedding.corners[v + expected.positions.size()], Eigen::Vector4i::Constant(particle));
    }

    auto again = cook(source_, cooked_);
    ASSERT_TRUE(again) << again.unwrap_err();
    EXPECT_EQ(again.unwrap().compiled, 0U);
    EXPECT_EQ(again.unwrap().up_to_date, 1U);
}

TEST_F(PrefabCookTest, GeneratedSolidsAndRodsCookTheirMeshesAndSurfaces) {
    nlohmann::json json = document("tests/props");
    json["nodes"] = {{{"name", "jelly"}}, {{"name", "cable"}}};
    json["deformables"] = {{{"name", "jelly"},
                            {"node", "jelly"},
                            {"material", "materials/jelly"},
                            {"mesh", {{"box", {{"size", {0.2, 0.2, 0.2}}, {"cells", {2, 2, 2}}}}}}},
                           {{"name", "cable"},
                            {"node", "cable"},
                            {"material", "materials/cable"},
                            {"mesh", {{"line", {{"from", {0, 0, 0}}, {"to", {0.8, 0, 0}}, {"segments", 4}}}}},
                            {"mass", 0.05},
                            {"surface", {{"radius", 0.01}}}}};
    writeJson(source_.path / "props.prefab.json", json);
    auto cooked = cook(source_, cooked_);
    ASSERT_TRUE(cooked) << cooked.unwrap_err();

    const auto jelly = read<TetMeshAsset>(cooked_, "tests/props/meshes/jelly.cooked.vtetmesh");
    EXPECT_EQ(jelly.mesh->pointCount(), 27U);
    const auto jelly_derived =
        read<physics::DerivedDeformableAsset>(cooked_, "tests/props/derived/jelly.cooked.vderived");
    EXPECT_EQ(jelly_derived.derivation.tets.size(), jelly.mesh->tetCount());
    ASSERT_EQ(jelly_derived.embeddings.size(), 1U);
    EXPECT_EQ(jelly_derived.embeddings[0].pointCount(), 6U * 9U);

    const auto cable = read<PolylineAsset>(cooked_, "tests/props/meshes/cable.cooked.vpolyline");
    EXPECT_EQ(cable.line->positions().size(), 5U);
    const auto cable_derived =
        read<physics::DerivedDeformableAsset>(cooked_, "tests/props/derived/cable.cooked.vderived");
    EXPECT_EQ(cable_derived.derivation.rods.size(), 3U);
    ASSERT_EQ(cable_derived.embeddings.size(), 1U);
    EXPECT_EQ(cable_derived.embeddings[0].pointCount(), 5U * geometry::tube_sides);
    const auto prefab = read<PrefabAsset>(cooked_, "tests/props.cooked.vprefab");
    EXPECT_EQ(prefab.deformables[1].mass.value_or(0.0), 0.05);
}

TEST_F(PrefabCookTest, MeshesNamedByIdLoadThroughTheAssetServiceAndEmbedEveryRendererAtTheNode) {
    writeJson(source_.path / "hammock.prefab.json", hammock());
    ASSERT_TRUE(cook(source_, cooked_));
    serve({vernon_base_dir + "assets/builtin/", cooked_.path});

    nlohmann::json json = document("tests/reused");
    json["nodes"] = {{{"name", "sheet"},
                      {"renderers",
                       {{{"name", "front"}, {"mesh", "tests/hammock/meshes/sheet_surface"}},
                        {{"name", "plain"}, {"mesh", "tests/hammock/meshes/sheet"}}}}}};
    json["deformables"] = {{{"name", "sheet"},
                            {"node", "sheet"},
                            {"material", "materials/canvas"},
                            {"mesh", {{"triangles", "tests/hammock/meshes/sheet"}}}}};
    const TemporaryRoot source;
    const TemporaryRoot output;
    writeJson(source.path / "reused.prefab.json", json);
    auto cooked = cook(source, output);
    ASSERT_TRUE(cooked) << cooked.unwrap_err();
    EXPECT_EQ(output.files(), (std::set<std::string>{"tests/reused.prefab.cooked.json", "tests/reused.cooked.vprefab",
                                                     "tests/reused/derived/sheet.cooked.vderived"}));
    const auto prefab = read<PrefabAsset>(output, "tests/reused.cooked.vprefab");
    EXPECT_EQ(prefab.deformables[0].mesh.string(), "tests/hammock/meshes/sheet");
    const auto derived = read<physics::DerivedDeformableAsset>(output, "tests/reused/derived/sheet.cooked.vderived");
    ASSERT_EQ(derived.embeddings.size(), 2U);
    EXPECT_EQ(derived.embeddings[0].pointCount(), 40U);
    EXPECT_EQ(derived.embeddings[1].pointCount(), 20U);
}

TEST_F(PrefabCookTest, PrimitivesCookToRendererMeshesAndShapeCollidersThatDeformablesEmbed) {
    const nlohmann::json capsule = {{"capsule", {{"length", 0.4}, {"radius", 0.015}}}};
    nlohmann::json json = document("tests/frame");
    json["nodes"] = {
        {{"name", "post"}, {"renderers", {{{"name", "post"}, {"mesh", capsule}}}}},
        {{"name", "jelly"}, {"renderers", {{{"name", "skin"}, {"mesh", {{"box", {{"size", {0.2, 0.2, 0.2}}}}}}}}}}};
    nlohmann::json held = capsule;
    held["translation"] = {0, 0, 0.2};
    held["material"] = "materials/steel";
    json["collisions"] = {{{"name", "post"},
                           {"node", "post"},
                           {"collider",
                            {{"shapes",
                              {held,
                               {{"sphere", {{"radius", 0.02}}}},
                               {{"plane", nlohmann::json::object()}, {"translation", {0, 0, -0.1}}}}}}}}};
    json["deformables"] = {
        {{"name", "jelly"},
         {"node", "jelly"},
         {"material", "materials/jelly"},
         {"mesh", {{"box", {{"size", {0.2, 0.2, 0.2}}, {"cells", {2, 2, 2}}, {"origin", {-0.1, -0.1, -0.1}}}}}}}};
    writeJson(source_.path / "frame.prefab.json", json);
    auto cooked = cook(source_, cooked_);
    ASSERT_TRUE(cooked) << cooked.unwrap_err();
    const std::set<std::string> files = cooked_.files();
    for (const char *file :
         {"tests/frame/meshes/post.cooked.vmesh", "tests/frame/meshes/skin.cooked.vmesh",
          "tests/frame/colliders/post.cooked.vcollider", "tests/frame/derived/jelly.cooked.vderived"}) {
        EXPECT_EQ(files.count(file), 1U) << file;
    }

    const auto prefab = read<PrefabAsset>(cooked_, "tests/frame.cooked.vprefab");
    EXPECT_EQ(prefab.nodes[0].renderers[0].mesh.string(), "tests/frame/meshes/post");
    EXPECT_EQ(prefab.nodes[1].renderers.size(), 1U);
    EXPECT_EQ(prefab.collisions[0].collider.string(), "tests/frame/colliders/post");
    const auto collider = read<physics::ColliderAsset>(cooked_, "tests/frame/colliders/post.cooked.vcollider");
    ASSERT_EQ(collider.shapes.size(), 3U);
    const auto *plane = std::get_if<geometry::PlaneSurface3f>(&collider.shapes[2].shape);
    ASSERT_NE(plane, nullptr);
    EXPECT_EQ(plane->normal, Eigen::Vector3f::UnitZ());
    EXPECT_EQ(plane->distance, 0.0F);
    EXPECT_EQ(collider.shapes[2].pose.translation(), Eigen::Vector3d(0, 0, -0.1));
    const auto *axis = std::get_if<geometry::Capsule3f>(&collider.shapes[0].shape);
    ASSERT_NE(axis, nullptr);
    EXPECT_FLOAT_EQ(axis->length(), 0.4F);
    EXPECT_EQ(collider.shapes[0].pose.translation(), Eigen::Vector3d(0, 0, 0.2));
    EXPECT_EQ(collider.shapes[0].material.value_or(asset::AssetId()).string(), "materials/steel");
    EXPECT_TRUE(std::holds_alternative<geometry::Sphere3f>(collider.shapes[1].shape));

    const auto post = read<MeshAsset>(cooked_, "tests/frame/meshes/post.cooked.vmesh");
    const auto drawn = render::geometryMesh(post.geometry);
    ASSERT_NE(drawn, nullptr);
    Eigen::Vector3f reach = Eigen::Vector3f::Zero();
    for (const Eigen::Vector3f &position : drawn->positions()) {
        reach = reach.cwiseMax(position.cwiseAbs());
    }
    EXPECT_NEAR(reach.z(), 0.215F, 1e-6F);
    EXPECT_NEAR(reach.y(), 0.015F, 1e-6F);

    const auto derived = read<physics::DerivedDeformableAsset>(cooked_, "tests/frame/derived/jelly.cooked.vderived");
    ASSERT_EQ(derived.embeddings.size(), 1U);
    EXPECT_EQ(derived.embeddings[0].pointCount(), geometry::boxMesh(Eigen::Vector3f::Constant(0.2F)).pointCount());
}

TEST_F(PrefabCookTest, CookedDeformablesSpawnAtTheirNodesHeldByTheirAttachments) {
    nlohmann::json json = hammock();
    json["deformables"][0].erase("surface");
    writeJson(source_.path / "hammock.prefab.json", json);
    ASSERT_TRUE(cook(source_, cooked_));
    const TemporaryRoot materials;
    nlohmann::json canvas = {{"schema_version", 2},
                             {"type", "physics_material"},
                             {"id", "materials/canvas"},
                             {"density", 200.0},
                             {"elastic", {{"young", 5.0e6}, {"poisson", 0.3}}}};
    writeJson(materials.path / "canvas.physics_material.json", canvas);
    serve({vernon_base_dir + "assets/builtin/", cooked_.path, materials.path});
    world::World world{world::WorldOptions{1}};
    world.addDerivation<TransformHierarchy>();
    const auto prefab = asset::AssetService::load<PrefabAsset>(asset::AssetId("tests/hammock"));
    ASSERT_TRUE(prefab) << prefab.unwrap_err();

    auto unshelled = physics::spawnSimulated(world, *prefab.unwrap());
    ASSERT_FALSE(unshelled);
    EXPECT_NE(unshelled.unwrap_err().find("needs a shell section for a cloth"), std::string::npos)
        << unshelled.unwrap_err();

    canvas["shell"] = {{"thickness", 0.001}, {"bending", 1.0e-5}};
    writeJson(materials.path / "canvas.physics_material.json", canvas);
    serve({vernon_base_dir + "assets/builtin/", cooked_.path, materials.path});
    const auto reloaded = asset::AssetService::load<PrefabAsset>(asset::AssetId("tests/hammock"));
    ASSERT_TRUE(reloaded) << reloaded.unwrap_err();
    auto spawned = physics::spawnSimulated(world, *reloaded.unwrap());
    ASSERT_TRUE(spawned) << spawned.unwrap_err();
    const world::Entity frame = spawned.unwrap().nodes[0];
    const world::Entity sheet = spawned.unwrap().nodes[1];
    const auto deformable = world.get<physics::Deformable>(sheet);
    ASSERT_TRUE(deformable);
    EXPECT_EQ(deformable->get().kind, physics::SimulationMesh::Triangles);
    EXPECT_EQ(deformable->get().mesh.string(), "tests/hammock/meshes/sheet");
    EXPECT_EQ(deformable->get().derivation.string(), "tests/hammock/derived/sheet");
    EXPECT_EQ(deformable->get().drag, 1.0);
    EXPECT_TRUE(deformable->get().self_contact);
    const auto held = world.get<physics::DeformableAttachments>(sheet);
    ASSERT_TRUE(held);
    ASSERT_EQ(held->get().attachments.size(), 1U);
    EXPECT_EQ(held->get().attachments[0].name, "hem");
    EXPECT_EQ(held->get().attachments[0].to, frame);
    EXPECT_EQ(held->get().attachments[0].stiffness, 0.0);
    EXPECT_FALSE(world.has<physics::Deformable>(frame));

    std::vector<world::Entity> parts;
    world.each<DeformedBy>([&](world::Entity part, const DeformedBy &by) {
        EXPECT_EQ(by.deformable, sheet);
        parts.push_back(part);
    });
    ASSERT_EQ(parts.size(), 1U) << "the sheet's surface is its one renderer";
    const auto drawing = world.get<MeshRenderer>(parts[0]);
    ASSERT_TRUE(drawing);
    auto record = Mesh::cast(world, drawing->get().mesh);
    ASSERT_TRUE(record) << record.unwrap_err();
    EXPECT_EQ(record.unwrap().geometry().kind, render::deformedMeshKind());
    const auto derived = asset::AssetService::load<physics::DerivedDeformableAsset>(deformable->get().derivation);
    ASSERT_TRUE(derived) << derived.unwrap_err();
    const auto rest = world.get<Deformation>(parts[0]);
    ASSERT_TRUE(rest);
    ASSERT_EQ(rest->get().pose->particles.size(), derived.unwrap()->rest.size());
    for (usize particle = 0; particle < derived.unwrap()->rest.size(); ++particle) {
        EXPECT_EQ(rest->get().pose->particles[particle], derived.unwrap()->rest[particle].cast<f32>())
            << "the surface draws the sheet at rest before it steps";
    }
    EXPECT_EQ(spawned.unwrap().resources.meshes.count("tests/hammock/meshes/sheet_surface"), 0U)
        << "a deformable's renderer has no static record";
}

TEST_F(PrefabCookTest, DocumentsRejectWhatCannotCook) {
    const std::vector<std::pair<std::function<void(nlohmann::json &)>, std::string>> cases{
        {[](nlohmann::json &json) { json["bones"] = nlohmann::json::array(); }, "bones"},
        {[](nlohmann::json &json) { json["nodes"][1]["parent"] = "sheet"; }, "not an earlier node"},
        {[](nlohmann::json &json) {
             json["nodes"][1]["name"] = "frame";
             json["deformables"][0]["node"] = "frame";
         },
         "several nodes are named"},
        {[](nlohmann::json &json) { json["nodes"][1]["rotation"] = {0, 0, 0, 0}; }, "nonzero rotation"},
        {[](nlohmann::json &json) { json["deformables"][0]["mesh"]["box"] = nlohmann::json::object(); },
         "mesh must be an object of one key"},
        {[](nlohmann::json &json) { json["deformables"][0]["mesh"] = {{"sphere", 1}}; }, "is none of"},
        {[](nlohmann::json &json) { json["deformables"][0]["mesh"]["grid"]["cells"] = {0, 3}; }, "positive integers"},
        {[](nlohmann::json &json) { json["deformables"][0]["stiffness"] = 1.0; }, "unknown key 'stiffness'"},
        {[](nlohmann::json &json) { json["deformables"][0]["self_contact"] = 1; },
         "self_contact that is true or false"},
        {[](nlohmann::json &json) { json["deformables"][0].erase("material"); }, "material"},
        {[](nlohmann::json &json) { json["attachments"][0]["deformable"] = "rope"; }, "does not exist"},
        {[](nlohmann::json &json) { json["attachments"][0]["low"] = {0, 0}; }, "low of 3 numbers"},
        {[](nlohmann::json &json) {
             json["nodes"][0]["renderers"] = {{{"name", "post"}, {"mesh", {{"cone", {{"radius", 1}}}}}}};
         },
         "needs one of box, sphere and capsule"},
        {[](nlohmann::json &json) {
             json["collisions"] = {
                 {{"name", "post"},
                  {"node", "frame"},
                  {"collider", {{"shapes", {{{"sphere", {{"radius", 0.1}}}, {"box", {{"size", {1, 1, 1}}}}}}}}}}};
         },
         "both a box and a sphere"},
        {[](nlohmann::json &json) {
             json["collisions"] = {
                 {{"name", "post"},
                  {"node", "frame"},
                  {"collider", {{"shapes", {{{"plane", nlohmann::json::object()}, {"box", {{"size", {1, 1, 1}}}}}}}}}}};
         },
         "both a plane and a box"},
        {[](nlohmann::json &json) {
             json["collisions"] = {{{"name", "post"},
                                    {"node", "frame"},
                                    {"collider", {{"shapes", {{{"plane", {{"normal", {0, 0, 1}}}}}}}}}}};
         },
         "plane takes no keys"},
        {[](nlohmann::json &json) {
             json["collisions"] = {
                 {{"name", "post"}, {"node", "frame"}, {"collider", {{"shapes", nlohmann::json::array()}}}}};
         },
         "collision 'post'"}};
    for (const auto &[edit, message] : cases) {
        nlohmann::json json = hammock();
        edit(json);
        auto parsed = PrefabDocument::parse(json);
        ASSERT_FALSE(parsed) << message;
        EXPECT_NE(parsed.unwrap_err().find(message), std::string::npos) << parsed.unwrap_err();
    }
}

TEST_F(PrefabCookTest, CooksFailOnWhatOnlyTheGeometryOrTheWholePrefabReveals) {
    const std::vector<std::pair<std::function<void(nlohmann::json &)>, std::string>> cases{
        {[](nlohmann::json &json) {
             json["deformables"][0]["mesh"] = {{"line", {{"from", {0, 0, 0}}, {"to", {1, 0, 0}}, {"segments", 2}}}};
             json["deformables"][0].erase("surface");
         },
         "surface radius"},
        {[](nlohmann::json &json) { json["nodes"][1]["renderers"] = {{{"name", "a"}, {"mesh", "tests/none"}}}; },
         "surface is drawn only at a node without renderers"},
        {[](nlohmann::json &json) { json["deformables"][0]["drag"] = -1.0; }, "drag that is not negative"}};
    for (const auto &[edit, message] : cases) {
        const TemporaryRoot source;
        const TemporaryRoot output;
        nlohmann::json json = hammock();
        edit(json);
        writeJson(source.path / "hammock.prefab.json", json);
        auto cooked = cook(source, output);
        ASSERT_FALSE(cooked) << message;
        EXPECT_NE(cooked.unwrap_err().find(message), std::string::npos) << cooked.unwrap_err();
    }
}

TEST_F(PrefabCookTest, AContinuumMarkedAsABedSpawnsAsOne) {
    const auto sandbox = [] {
        nlohmann::json json = document("tests/sandbox");
        json["nodes"] = {{{"name", "bed"}}, {{"name", "heap"}, {"translation", {0, 0, 0.2}}}};
        json["continua"] = {{{"name", "bed"},
                             {"node", "bed"},
                             {"material", "physics/materials/sand"},
                             {"box", {{"size", {0.3, 0.2, 0.06}}}},
                             {"bed", true}},
                            {{"name", "heap"},
                             {"node", "heap"},
                             {"material", "physics/materials/sand"},
                             {"sphere", {{"radius", 0.05}}}}};
        return json;
    };
    writeJson(source_.path / "sandbox.prefab.json", sandbox());
    auto cooked = cook(source_, cooked_);
    ASSERT_TRUE(cooked) << cooked.unwrap_err();
    const auto prefab = read<PrefabAsset>(cooked_, "tests/sandbox.cooked.vprefab");
    ASSERT_EQ(prefab.continua.size(), 2U);
    EXPECT_TRUE(prefab.continua[0].bed);
    EXPECT_FALSE(prefab.continua[1].bed);

    serve({vernon_base_dir + "assets/builtin/", cooked_.path});
    world::World world{world::WorldOptions{1}};
    world.addDerivation<TransformHierarchy>();
    const auto loaded = asset::AssetService::load<PrefabAsset>(asset::AssetId("tests/sandbox"));
    ASSERT_TRUE(loaded) << loaded.unwrap_err();
    auto spawned = physics::spawnSimulated(world, *loaded.unwrap());
    ASSERT_TRUE(spawned) << spawned.unwrap_err();
    const auto bed = world.get<physics::Continuum>(spawned.unwrap().nodes[0]);
    const auto heap = world.get<physics::Continuum>(spawned.unwrap().nodes[1]);
    ASSERT_TRUE(bed && heap);
    EXPECT_TRUE(bed->get().bed);
    EXPECT_FALSE(bed->get().follow.valid()) << "code sets what a bed follows";
    EXPECT_FALSE(heap->get().bed);

    const std::vector<std::pair<std::function<void(nlohmann::json &)>, std::string>> cases{
        {[](nlohmann::json &json) { json["continua"][1]["bed"] = true; }, "a bed, which fills a box"},
        {[](nlohmann::json &json) {
             json["continua"][1].erase("sphere");
             json["continua"][1]["box"] = {{"size", {0.1, 0.1, 0.1}}};
             json["continua"][1]["bed"] = true;
         },
         "a second bed"},
        {[](nlohmann::json &json) { json["continua"][0]["bed"] = 1; }, "bed that is true or false"}};
    for (const auto &[edit, message] : cases) {
        const TemporaryRoot source;
        const TemporaryRoot output;
        nlohmann::json json = sandbox();
        edit(json);
        writeJson(source.path / "sandbox.prefab.json", json);
        auto failed = cook(source, output);
        ASSERT_FALSE(failed) << message;
        EXPECT_NE(failed.unwrap_err().find(message), std::string::npos) << failed.unwrap_err();
    }
}

} // namespace
} // namespace vernon

#include "geometry/surface_mesh/shapes.h"
#include "model/mesh_build.h"
#include "model/model.h"
#include "model/model_asset_providers.h"
#include "render/material/asset/surface_material.h"
#include "render/scene/mesh_geometry.h"
#include "scene/render_proxies.h"
#include "scene/render_records.h"
#include "testing/common.h"

#include <gtest/gtest.h>

#include <array>
#include <map>
#include <memory>

namespace vernon {
namespace {

using world::Entity;
using Rigid = utils::RigidTransform<f64, 3>;

class RenderRecordsTest : public AppTestEnvironment {
protected:
    void SetUp() override {
        world_.addDerivation<TransformHierarchy>();
        world_.addDerivation<RenderProxies>();
    }

    void TearDown() override { expectValid(); }

    void expectValid() {
        for (auto valid : {validateProxies(world_), world_.validate()}) {
            EXPECT_TRUE(valid) << valid.unwrap_err();
        }
    }

    static render::Geometry geometryOf(geometry::SurfaceMesh mesh,
                                       render::GeometryUsage usage = render::GeometryUsage::Static) {
        auto built = buildGeometry(std::move(mesh), usage);
        EXPECT_TRUE(built) << built.unwrap_err();
        return std::move(built).unwrap();
    }

    /// A 2 m plane weighted fully to joint 1, so its skin needs two joints.
    static geometry::SurfaceMesh skinnedPlane() {
        geometry::SurfaceMesh mesh = geometry::planeMesh(2.0F, 2.0F);
        mesh.attributes()
            .add(geometry::attributes::joint_indices, Eigen::Vector4i(1, 0, 0, 0))
            .expect("a fresh attribute");
        mesh.attributes()
            .add(geometry::attributes::joint_weights, Eigen::Vector4f(1.0F, 0.0F, 0.0F, 0.0F))
            .expect("a fresh attribute");
        return mesh;
    }

    static MaterialRef unlit() {
        auto built = render::material::makeUnlitMaterial({});
        EXPECT_TRUE(built) << built.unwrap_err();
        return std::make_shared<const render::material::MaterialInstance>(std::move(built).unwrap());
    }

    Entity mesh(geometry::SurfaceMesh surface = geometry::planeMesh(2.0F, 2.0F), Entity owner = {}) {
        return Mesh::spawn(world_, "mesh", owner, geometryOf(std::move(surface))).unwrap().entity();
    }

    Entity material(Entity owner = {}) { return Material::spawn(world_, "material", owner, unlit()).unwrap().entity(); }

    Entity renderer(Entity mesh_record, std::map<u32, Entity> materials = {}, Entity parent = {}) {
        return spawnRenderer(spawnPart(world_, "renderer", parent, Rigid{}), mesh_record, std::move(materials));
    }

    Entity spawnRenderer(Entity entity, Entity mesh_record, std::map<u32, Entity> materials) {
        EXPECT_TRUE(world_.set(entity, MeshRenderer{mesh_record, std::move(materials)}));
        return entity;
    }

    const DrawnProxy &drawn(Entity entity) { return world_.get<DrawnProxy>(entity).expect("a drawn renderer").get(); }

    static Rigid at(const Eigen::Vector3d &position) { return Rigid::from({}, position).unwrap(); }

    world::World world_{world::WorldOptions{1}};
};

TEST_F(RenderRecordsTest, RecordsRefuseWhatTheirRowsCouldNotHold) {
    const Entity dead = world_.create();
    ASSERT_TRUE(world_.destroy(dead));
    EXPECT_FALSE(Mesh::spawn(world_, "orphan", dead, geometryOf(geometry::planeMesh(1.0F, 1.0F))));
    EXPECT_FALSE(Material::spawn(world_, "orphan", dead, unlit()));
    EXPECT_FALSE(Material::spawn(world_, "empty", {}, nullptr));

    const Mesh still = Mesh::cast(world_, mesh()).unwrap();
    EXPECT_FALSE(still.write(still.geometry().input)) << "a Static mesh takes no writes";
    EXPECT_FALSE(still.set(geometryOf(geometry::boxMesh(), render::GeometryUsage::Dynamic)))
        << "a record keeps its usage";
    ASSERT_TRUE(still.set(geometryOf(geometry::boxMesh())));
    EXPECT_EQ(still.geometry().sections.size(), 1U);

    const Mesh dynamic =
        Mesh::spawn(world_, "dynamic", {}, geometryOf(geometry::planeMesh(2.0F, 2.0F), render::GeometryUsage::Dynamic))
            .unwrap();
    EXPECT_FALSE(dynamic.write(render::meshInput(std::make_shared<const geometry::SurfaceMesh>(geometry::boxMesh()))))
        << "a write keeps the topology";
    const Entity material_record = material();
    EXPECT_FALSE(Material::cast(world_, material_record).unwrap().set(nullptr));
    EXPECT_FALSE(Mesh::cast(world_, material_record));
}

TEST_F(RenderRecordsTest, RenderersDrawTheirRecordsAndTheDefaultForSlotsWithoutOne) {
    const Entity material_record = material();
    const Entity not_a_record = world_.create();
    const Entity named = renderer(mesh(), {{0, material_record}});
    const Entity unnamed = renderer(mesh(), {{0, not_a_record}});
    EXPECT_EQ(drawn(named).section_materials, std::vector<Entity>{material_record});
    EXPECT_EQ(drawn(unnamed).section_materials, std::vector<Entity>{Entity{}});

    ASSERT_TRUE(world_.destroy(material_record));
    EXPECT_EQ(drawn(named).section_materials, std::vector<Entity>{Entity{}}) << "a dead record's section resets";
    ASSERT_TRUE(world_.set(not_a_record, MaterialResource{unlit()}));
    EXPECT_EQ(drawn(unnamed).section_materials, std::vector<Entity>{not_a_record}) << "a new record shows";
}

TEST_F(RenderRecordsTest, RenderersOfNoRecordOrNoPlaceDeriveNothing) {
    const Entity asset = world_.create();
    const Entity mesh_record = mesh(geometry::planeMesh(2.0F, 2.0F), asset);
    const Entity placed = renderer(mesh_record);
    const Entity unplaced = spawnRenderer(world_.create(), mesh_record, {});
    EXPECT_TRUE(world_.has<DrawnProxy>(placed));
    EXPECT_FALSE(world_.has<DrawnProxy>(unplaced));
    EXPECT_FALSE(world_.has<UndrawnProxy>(unplaced));

    ASSERT_TRUE(world_.destroy(asset));
    EXPECT_FALSE(world_.alive(mesh_record)) << "a record lives as long as its owner";
    EXPECT_FALSE(world_.has<DrawnProxy>(placed));
    EXPECT_FALSE(world_.has<UndrawnProxy>(placed));
    ASSERT_TRUE(world_.remove<MeshRenderer>(placed));
    expectValid();
}

TEST_F(RenderRecordsTest, MeshInstancesDrawRelativeToTheirEntityAndNoneDrawNothing) {
    const Entity parent = spawnPart(world_, "parent", {}, at({0.0, 5.0, 0.0}));
    const Entity entity = renderer(mesh(), {}, parent);
    EXPECT_TRUE(drawn(entity).instances.empty());

    const auto sheared = utils::AffineTransform<f64, 3>::from(
                             (Eigen::Matrix3d() << 2.0, 1.0, 0.0, 0.0, 3.0, 0.0, 0.0, 0.0, 4.0).finished(),
                             Eigen::Vector3d(0.0, 0.0, 1.0))
                             .unwrap();
    ASSERT_TRUE(world_.set(entity, MeshInstances{{at({1.0, 0.0, 0.0}), sheared}}));
    const std::vector<render::ProxyTransform> &instances = drawn(entity).instances;
    ASSERT_EQ(instances.size(), 2U);
    EXPECT_EQ(instances[0].translation, Eigen::Vector3d(1.0, 0.0, 0.0)) << "relative to the entity";
    EXPECT_EQ(instances[1].translation, Eigen::Vector3d(0.0, 0.0, 1.0));
    EXPECT_EQ(instances[1].scale, utils::nearestVectorScale(SpaceTransform(sheared)).unwrap().scale().cast<f32>())
        << "a shear is dropped";
    EXPECT_EQ(drawn(entity).transform.translation, Eigen::Vector3d(0.0, 5.0, 0.0));

    ASSERT_TRUE(world_.set(parent, ParentFromLocal{{}, at({0.0, 7.0, 0.0})}));
    EXPECT_EQ(drawn(entity).instances.size(), 2U) << "moving the entity keeps its instances";

    ASSERT_TRUE(world_.set(entity, MeshInstances{}));
    EXPECT_FALSE(world_.has<DrawnProxy>(entity));
    EXPECT_FALSE(world_.has<UndrawnProxy>(entity));
    ASSERT_TRUE(world_.remove<MeshInstances>(entity));
    EXPECT_TRUE(drawn(entity).instances.empty());
}

TEST_F(RenderRecordsTest, SelectionFollowsOwnership) {
    const Entity mesh_record = mesh();
    const Entity owner = renderer(mesh_record);
    const Entity part = renderer(mesh_record, {}, owner);
    const Entity grandpart = renderer(mesh_record, {}, part);
    ASSERT_TRUE(world_.set(part, world::OwnedBy{owner}));
    ASSERT_TRUE(world_.set(grandpart, world::OwnedBy{part}));
    const Entity other = renderer(mesh_record);

    ASSERT_TRUE(world_.set(owner, Selected{}));
    for (const Entity entity : {owner, part, grandpart}) {
        EXPECT_TRUE(drawn(entity).selected) << world::describe(entity);
    }
    EXPECT_FALSE(drawn(other).selected);

    ASSERT_TRUE(world_.remove<world::OwnedBy>(part));
    EXPECT_TRUE(drawn(owner).selected);
    EXPECT_FALSE(drawn(part).selected);
    EXPECT_FALSE(drawn(grandpart).selected) << "leaving an owner leaves its selection, what it owns too";

    ASSERT_TRUE(world_.set(part, world::OwnedBy{other}));
    ASSERT_TRUE(world_.set(other, Selected{}));
    EXPECT_TRUE(drawn(grandpart).selected);
    ASSERT_TRUE(world_.remove<Selected>(other));
    EXPECT_FALSE(drawn(grandpart).selected);
}

TEST_F(RenderRecordsTest, JointMovesReposeTheirSkinsAndNothingElse) {
    const Entity entity = renderer(mesh(skinnedPlane()));
    ASSERT_NE(dynamic_cast<const render::SkinPose *>(drawn(entity).kind_data.get()), nullptr)
        << "a skinned mesh without a skin draws its bind pose";
    const std::array<Entity, 2> joints{spawnPart(world_, "root joint", {}, Rigid{}),
                                       spawnPart(world_, "joint", {}, at({2.0, 0.0, 0.0}))};
    const Entity unrelated = spawnPart(world_, "unrelated", {}, Rigid{});
    ASSERT_TRUE(world_.set(entity, Skin{{joints[0], joints[1]}, {}}));
    const std::shared_ptr<const render::GeometryKindData> posed = drawn(entity).kind_data;
    EXPECT_TRUE(drawn(entity).local_bounds.center().isApprox(Eigen::Vector3f(2.0F, 0.0F, 0.0F)));

    ASSERT_TRUE(world_.set(unrelated, ParentFromLocal{{}, at({5.0, 0.0, 0.0})}));
    ASSERT_TRUE(world_.set(joints[0], ParentFromLocal{{}, Rigid{}}));
    EXPECT_EQ(drawn(entity).kind_data, posed) << "equal matrices keep the pose";

    ASSERT_TRUE(world_.set(joints[1], ParentFromLocal{{}, at({0.0, 0.0, 2.0})}));
    EXPECT_NE(drawn(entity).kind_data, posed);
    EXPECT_TRUE(drawn(entity).local_bounds.center().isApprox(Eigen::Vector3f(0.0F, 0.0F, 2.0F)));

    world_.write<Skin>(entity)->get().joints = {joints[0]};
    EXPECT_FALSE(world_.has<DrawnProxy>(entity));
    const std::string &reason = world_.get<UndrawnProxy>(entity).expect("an undrawable renderer").get().reason;
    EXPECT_NE(reason.find("has 1 joints but the mesh weights 2"), std::string::npos) << reason;

    world_.write<Skin>(entity)->get().joints = {joints[0], joints[1]};
    EXPECT_TRUE(world_.has<DrawnProxy>(entity));
    EXPECT_FALSE(world_.has<UndrawnProxy>(entity));
    ASSERT_TRUE(world_.destroy(joints[1]));
    EXPECT_NE(world_.get<UndrawnProxy>(entity).expect("a skin of a dead joint").get().reason.find("is not placed"),
              std::string::npos);
}

TEST_F(RenderRecordsTest, ImportedScenesSpawnRecordsTheirParentOwns) {
    ImportedScene scene;
    scene.meshes.push_back({"plane", geometryOf(geometry::planeMesh(2.0F, 2.0F))});
    scene.materials.push_back({"lit", {}, {}});
    ImportedNode node;
    node.name = "node";
    node.parent_from_local = Rigid{};
    node.renderers.push_back({"plane", 0, {{0, 0}}, none});
    node.renderers.push_back({"plane again", 0, {{0, 0}}, none});
    scene.nodes.push_back(node);
    auto prefab = insertModel(scene, asset::AssetId("tests/records/plane"));
    ASSERT_TRUE(prefab) << prefab.unwrap_err();
    const Entity parent = spawnPart(world_, "parent", {}, Rigid{});
    auto spawned = spawn(world_, *prefab.unwrap(), parent);
    ASSERT_TRUE(spawned) << spawned.unwrap_err();

    usize meshes = 0;
    world_.each<MeshResource>([&](Entity record, const MeshResource &) {
        ++meshes;
        EXPECT_EQ(world_.get<world::OwnedBy>(record).expect("an owned record").get().owner, parent);
    });
    EXPECT_EQ(meshes, 1U) << "renderers of one imported mesh share its record";
    ASSERT_TRUE(world_.destroy(parent));
    EXPECT_EQ(world_.size(), 0U);
}

} // namespace
} // namespace vernon

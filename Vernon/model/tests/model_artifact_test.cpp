#include "env.h"
#include "model/import/importer.h"
#include "model/model_artifact.h"
#include "render/scene/mesh_geometry.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iterator>

namespace vernon {
namespace {

using geometry::SurfaceMesh;
namespace attributes = geometry::attributes;

const std::vector<std::string> models{
    "assets/tests/models/gltf/cube/cube2.gltf",
    "assets/tests/models/gltf/simple_skin/scene.gltf",
    "assets/builtin/models/obj/marry/Marry.obj",
    "assets/tests/models/gltf/vertex_color/vertex_color.gltf",
};

/// The assets `model` splits into, its materials named `tests/materials/<index>`.
ModelAssets split(const std::string &model) {
    auto scene = importFile(vernon_base_dir + model);
    EXPECT_TRUE(scene) << scene.unwrap_err();
    if (!scene) {
        return {};
    }
    std::vector<asset::AssetId> materials;
    for (usize index = 0; index < scene.unwrap().materials.size(); ++index) {
        materials.emplace_back("tests/materials/" + std::to_string(index));
    }
    auto assets = splitScene(scene.unwrap(), asset::AssetId("tests/models/model"), materials);
    EXPECT_TRUE(assets) << assets.unwrap_err();
    return assets ? std::move(assets).unwrap() : ModelAssets{};
}

/// `index` with none as -1, for comparing.
i64 indexOrNone(Option<usize> index) { return index ? static_cast<i64>(*index) : -1; }

struct DrawnVertex {
    Eigen::Vector3f position;
    Eigen::Vector3f normal;
    Eigen::Vector4f tangent;
    Eigen::Vector2f uv;
    /// White for a mesh without colors.
    Eigen::Vector4f color;

    bool operator==(const DrawnVertex &other) const {
        return position == other.position && normal == other.normal && tangent == other.tangent && uv == other.uv &&
               color == other.color;
    }
};

/// What the vertex stage reads for each index the geometry draws.
std::vector<DrawnVertex> drawn(const render::Geometry &geometry) {
    const SurfaceMesh &mesh = *render::geometryMesh(geometry);
    const auto normals = mesh.attributes().get(attributes::normal);
    const auto tangents = mesh.attributes().get(attributes::tangent);
    const auto uvs = mesh.attributes().get(attributes::uv0);
    const auto colors = mesh.attributes().get(attributes::color0);
    std::vector<DrawnVertex> vertices;
    for (const u32 corner : geometry.payloadAs<render::MeshPayload>()->get().indices) {
        vertices.push_back({mesh.positions()[mesh.cornerPoint(geometry::CornerIndex(corner)).value],
                            normals->get()[corner], tangents->get()[corner], uvs->get()[corner],
                            colors ? colors->get()[corner] : Eigen::Vector4f::Ones()});
    }
    return vertices;
}

void expectSame(const MeshAsset &loaded, const MeshAsset &original) {
    EXPECT_EQ(loaded.geometry.kind, original.geometry.kind);
    EXPECT_EQ(loaded.geometry.usage, original.geometry.usage);
    EXPECT_EQ(loaded.geometry.sections, original.geometry.sections);
    EXPECT_EQ(loaded.geometry.bounds.minVertex(), original.geometry.bounds.minVertex());
    EXPECT_EQ(loaded.geometry.bounds.maxVertex(), original.geometry.bounds.maxVertex());
    EXPECT_TRUE(drawn(loaded.geometry) == drawn(original.geometry));
    const SurfaceMesh &mesh = *render::geometryMesh(loaded.geometry);
    const SurfaceMesh &source = *render::geometryMesh(original.geometry);
    EXPECT_EQ(mesh.positions(), source.positions());
    EXPECT_EQ(mesh.attributes().get(attributes::material_slot)->get(),
              source.attributes().get(attributes::material_slot)->get());
    EXPECT_EQ(geometry::materialSlotNames(mesh.attributes()), geometry::materialSlotNames(source.attributes()));
    EXPECT_EQ(mesh.attributes().has(attributes::color0.name), source.attributes().has(attributes::color0.name));
    EXPECT_EQ(mesh.attributes().has(attributes::joint_weights.name),
              source.attributes().has(attributes::joint_weights.name));
    if (source.attributes().has(attributes::joint_weights.name)) {
        EXPECT_EQ(mesh.attributes().get(attributes::joint_indices)->get(),
                  source.attributes().get(attributes::joint_indices)->get());
        EXPECT_EQ(mesh.attributes().get(attributes::joint_weights)->get(),
                  source.attributes().get(attributes::joint_weights)->get());
    }
    EXPECT_TRUE(loaded.materials == original.materials);
    ASSERT_EQ(loaded.skin.has_value(), original.skin.has_value());
    if (original.skin) {
        EXPECT_EQ(loaded.skin->bones, original.skin->bones);
        EXPECT_EQ(loaded.skin->inverse_binds, original.skin->inverse_binds);
    }
}

void expectSameTransform(const SpaceTransform &loaded, const SpaceTransform &original) {
    EXPECT_EQ(loaded.index(), original.index());
    EXPECT_EQ(utils::matrix(loaded), utils::matrix(original));
}

void expectSame(const SkeletonAsset &loaded, const SkeletonAsset &original) {
    ASSERT_EQ(loaded.bones.size(), original.bones.size());
    for (usize index = 0; index < original.bones.size(); ++index) {
        EXPECT_EQ(loaded.bones[index].name, original.bones[index].name);
        EXPECT_EQ(indexOrNone(loaded.bones[index].parent), indexOrNone(original.bones[index].parent));
        expectSameTransform(loaded.bones[index].parent_from_local, original.bones[index].parent_from_local);
    }
    ASSERT_EQ(loaded.joints.size(), original.joints.size());
    for (usize index = 0; index < original.joints.size(); ++index) {
        const SkeletonAsset::Joint &joint = loaded.joints[index];
        const SkeletonAsset::Joint &source = original.joints[index];
        EXPECT_EQ(joint.name, source.name);
        EXPECT_EQ(joint.type, source.type);
        EXPECT_EQ(joint.axis, source.axis);
        ASSERT_EQ(joint.range.has_value(), source.range.has_value());
        if (source.range) {
            EXPECT_EQ(joint.range->lower, source.range->lower);
            EXPECT_EQ(joint.range->upper, source.range->upper);
        }
        EXPECT_EQ(joint.damping, source.damping);
        EXPECT_EQ(joint.frictionloss, source.frictionloss);
        EXPECT_EQ(joint.stiffness, source.stiffness);
        EXPECT_EQ(joint.springref, source.springref);
        EXPECT_EQ(joint.armature, source.armature);
    }
}

/// A leg as a URDF describes one: a base fixed to its parent, a hip turning within limits against damping, friction
/// and a spring, and a foot sliding on a prismatic joint.
SkeletonAsset leg() {
    using Rigid = utils::RigidTransform<f64, 3>;
    SkeletonAsset skeleton;
    skeleton.bones = {{"base", none, Rigid{}},
                      {"thigh", 0, Rigid::from(utils::Rotation<f64, 3>{}, Eigen::Vector3d(0.0, 0.1, 0.0)).unwrap()},
                      {"foot", 1, Rigid::from(utils::Rotation<f64, 3>{}, Eigen::Vector3d(0.0, 0.0, -0.3)).unwrap()}};
    SkeletonAsset::Joint base{"base_mount", JointType::Fixed};
    SkeletonAsset::Joint hip{"hip", JointType::Revolute, Eigen::Vector3d::UnitY()};
    hip.range = physics::Interval{-1.5, 0.5};
    hip.damping = 0.1;
    hip.frictionloss = 0.05;
    hip.stiffness = 2.0;
    hip.springref = -0.2;
    hip.armature = 0.03;
    SkeletonAsset::Joint ankle{"ankle", JointType::Prismatic, -Eigen::Vector3d::UnitZ()};
    ankle.range = physics::Interval{0.0, 0.02};
    skeleton.joints = {base, hip, ankle};
    return skeleton;
}

/// A prefab whose leg is simulated, attached to its node `robot`, beside an animated skeleton and a free `crate`.
PrefabAsset simulatedLeg() {
    PrefabAsset prefab;
    prefab.nodes.push_back({"robot", std::monostate{}, utils::RigidTransform<f64, 3>{}, {}});
    prefab.nodes.push_back({"crate", std::monostate{}, utils::RigidTransform<f64, 3>{}, {}});
    prefab.skeletons.push_back({asset::AssetId("tests/leg"), 0, true});
    prefab.skeletons.push_back({asset::AssetId("tests/skin"), none});
    prefab.collisions = {{"thigh", PrefabAsset::Bone{0, "thigh"}, asset::AssetId("tests/leg/thigh"), {3U, 0xF0000005U}},
                         {"crate", usize{1}, asset::AssetId("tests/crate")}};
    prefab.bodies = {{PrefabAsset::Bone{0, "base"}, asset::AssetId("tests/leg/base")},
                     {PrefabAsset::Bone{0, "thigh"}, asset::AssetId("tests/leg/thigh")},
                     {usize{1}, none}};
    prefab.actuators = {{"hip_servo", 0, "hip", asset::AssetId("tests/servo"), 10.0, physics::Interval{-1.0, 1.0}},
                        {"ankle_motor", 0, "ankle", asset::AssetId("tests/motor"), -2.0, none}};
    prefab.nodes.push_back({"sheet", std::monostate{}, utils::RigidTransform<f64, 3>{}, {}});
    prefab.nodes.push_back({"cable", usize{0}, utils::RigidTransform<f64, 3>{}, {}});
    prefab.deformables = {{"sheet", 2, PrefabAsset::SimulationMesh::Triangles, asset::AssetId("tests/sheet"),
                           asset::AssetId("tests/derived/sheet"), asset::AssetId("tests/canvas"), none, 1.0},
                          {"cable", 3, PrefabAsset::SimulationMesh::Polyline, asset::AssetId("tests/cable"),
                           asset::AssetId("tests/derived/cable"), asset::AssetId("tests/rubber"), 0.05, 0.5}};
    prefab.attachments = {{"hem", 0, Eigen::Vector3d(-0.3, 0.3, 0.0), Eigen::Vector3d(0.3, 0.3, 0.0), none, 0.0},
                          {"plug", 1, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                           PrefabAsset::Place(PrefabAsset::Bone{0, "thigh"}), 2.0e4}};
    return prefab;
}

/// The place as text, for comparing.
std::string describe(const PrefabAsset::Place &place) {
    if (const auto *node = std::get_if<usize>(&place)) {
        return "node " + std::to_string(*node);
    }
    const auto &bone = std::get<PrefabAsset::Bone>(place);
    return "bone " + bone.bone + " of skeleton " + std::to_string(bone.skeleton);
}

std::string describe(const Option<physics::Interval> &interval) {
    return interval ? std::to_string(interval->lower) + " " + std::to_string(interval->upper) : "none";
}

void expectSameKeys(const std::vector<Eigen::VectorXf> &loaded, const std::vector<Eigen::VectorXf> &original) {
    ASSERT_EQ(loaded.size(), original.size());
    for (usize key = 0; key < original.size(); ++key) {
        EXPECT_EQ(loaded[key], original[key]);
    }
}

void expectSame(const AnimationAsset &loaded, const AnimationAsset &original) {
    EXPECT_EQ(loaded.name, original.name);
    ASSERT_EQ(loaded.channels.size(), original.channels.size());
    for (usize index = 0; index < original.channels.size(); ++index) {
        const KeyFrame &keys = loaded.channels[index].key_frame;
        const KeyFrame &source = original.channels[index].key_frame;
        EXPECT_EQ(loaded.channels[index].joint, original.channels[index].joint);
        EXPECT_EQ(keys.interpolation, source.interpolation);
        EXPECT_EQ(keys.channel, source.channel);
        EXPECT_EQ(keys.timeStamp, source.timeStamp);
        expectSameKeys(keys.transform, source.transform);
        expectSameKeys(keys.in_tangent, source.in_tangent);
        expectSameKeys(keys.out_tangent, source.out_tangent);
    }
}

/// The parent as text, for comparing.
std::string describe(const PrefabAsset::Parent &parent) {
    if (const auto *node = std::get_if<usize>(&parent)) {
        return "node " + std::to_string(*node);
    }
    if (const auto *bone = std::get_if<PrefabAsset::Bone>(&parent)) {
        return "bone " + bone->bone + " of skeleton " + std::to_string(bone->skeleton);
    }
    return "the prefab's parent";
}

void expectSame(const PrefabAsset &loaded, const PrefabAsset &original) {
    ASSERT_EQ(loaded.nodes.size(), original.nodes.size());
    for (usize index = 0; index < original.nodes.size(); ++index) {
        const PrefabAsset::Node &node = loaded.nodes[index];
        const PrefabAsset::Node &source = original.nodes[index];
        SCOPED_TRACE(source.name);
        EXPECT_EQ(node.name, source.name);
        EXPECT_EQ(describe(node.parent), describe(source.parent));
        expectSameTransform(node.parent_from_local, source.parent_from_local);
        ASSERT_EQ(node.renderers.size(), source.renderers.size());
        for (usize renderer = 0; renderer < source.renderers.size(); ++renderer) {
            EXPECT_EQ(node.renderers[renderer].name, source.renderers[renderer].name);
            EXPECT_TRUE(node.renderers[renderer].mesh == source.renderers[renderer].mesh);
            EXPECT_TRUE(node.renderers[renderer].materials == source.renderers[renderer].materials);
            EXPECT_EQ(indexOrNone(node.renderers[renderer].skeleton), indexOrNone(source.renderers[renderer].skeleton));
        }
    }
    ASSERT_EQ(loaded.skeletons.size(), original.skeletons.size());
    for (usize index = 0; index < original.skeletons.size(); ++index) {
        EXPECT_TRUE(loaded.skeletons[index].skeleton == original.skeletons[index].skeleton);
        EXPECT_EQ(indexOrNone(loaded.skeletons[index].node), indexOrNone(original.skeletons[index].node));
        EXPECT_EQ(loaded.skeletons[index].self_collision, original.skeletons[index].self_collision);
    }
    EXPECT_TRUE(loaded.animations == original.animations);
    ASSERT_EQ(loaded.collisions.size(), original.collisions.size());
    for (usize index = 0; index < original.collisions.size(); ++index) {
        EXPECT_EQ(loaded.collisions[index].name, original.collisions[index].name);
        EXPECT_EQ(describe(loaded.collisions[index].at), describe(original.collisions[index].at));
        EXPECT_TRUE(loaded.collisions[index].collider == original.collisions[index].collider);
        EXPECT_EQ(loaded.collisions[index].filter.groups, original.collisions[index].filter.groups);
        EXPECT_EQ(loaded.collisions[index].filter.mask, original.collisions[index].filter.mask);
    }
    ASSERT_EQ(loaded.bodies.size(), original.bodies.size());
    for (usize index = 0; index < original.bodies.size(); ++index) {
        EXPECT_EQ(describe(loaded.bodies[index].at), describe(original.bodies[index].at));
        const auto id = [](const Option<asset::AssetId> &body) { return body ? body->string() : std::string(); };
        EXPECT_EQ(id(loaded.bodies[index].body), id(original.bodies[index].body));
    }
    ASSERT_EQ(loaded.actuators.size(), original.actuators.size());
    for (usize index = 0; index < original.actuators.size(); ++index) {
        const PrefabAsset::Actuator &actuator = loaded.actuators[index];
        const PrefabAsset::Actuator &source = original.actuators[index];
        EXPECT_EQ(actuator.name, source.name);
        EXPECT_EQ(actuator.skeleton, source.skeleton);
        EXPECT_EQ(actuator.joint, source.joint);
        EXPECT_TRUE(actuator.motor == source.motor);
        EXPECT_EQ(actuator.gear, source.gear);
        EXPECT_EQ(describe(actuator.control_range), describe(source.control_range));
    }
    ASSERT_EQ(loaded.deformables.size(), original.deformables.size());
    for (usize index = 0; index < original.deformables.size(); ++index) {
        const PrefabAsset::Deformable &deformable = loaded.deformables[index];
        const PrefabAsset::Deformable &source = original.deformables[index];
        EXPECT_EQ(deformable.name, source.name);
        EXPECT_EQ(deformable.node, source.node);
        EXPECT_EQ(deformable.kind, source.kind);
        EXPECT_TRUE(deformable.mesh == source.mesh);
        EXPECT_TRUE(deformable.derived == source.derived);
        EXPECT_TRUE(deformable.material == source.material);
        EXPECT_EQ(deformable.mass.value_or(-1.0), source.mass.value_or(-1.0));
        EXPECT_EQ(deformable.drag, source.drag);
    }
    ASSERT_EQ(loaded.attachments.size(), original.attachments.size());
    for (usize index = 0; index < original.attachments.size(); ++index) {
        const PrefabAsset::Attachment &attachment = loaded.attachments[index];
        const PrefabAsset::Attachment &source = original.attachments[index];
        EXPECT_EQ(attachment.name, source.name);
        EXPECT_EQ(attachment.deformable, source.deformable);
        EXPECT_EQ(attachment.low, source.low);
        EXPECT_EQ(attachment.high, source.high);
        EXPECT_EQ(attachment.to ? describe(*attachment.to) : "world", source.to ? describe(*source.to) : "world");
        EXPECT_EQ(attachment.stiffness, source.stiffness);
    }
}

class ModelArtifactTest : public ::testing::Test {
protected:
    ModelArtifactTest() {
        const auto suffix = std::chrono::steady_clock::now().time_since_epoch().count();
        directory_ = std::filesystem::temp_directory_path() / ("vernon_model_artifact_" + std::to_string(suffix));
        std::filesystem::create_directories(directory_);
    }
    ModelArtifactTest(const ModelArtifactTest &) = delete;
    ModelArtifactTest &operator=(const ModelArtifactTest &) = delete;
    ModelArtifactTest(ModelArtifactTest &&) = delete;
    ModelArtifactTest &operator=(ModelArtifactTest &&) = delete;
    ~ModelArtifactTest() override { std::filesystem::remove_all(directory_); }

    template <typename T> std::filesystem::path artifact(const std::string &name) const {
        return directory_ / (name + std::string(ArtifactType<T>::extension));
    }

    template <typename T> void expectRoundTrip(const T &asset) {
        ASSERT_TRUE(writeArtifact(asset, 7, artifact<T>("asset")));
        auto loaded = readArtifact<T>(artifact<T>("asset"), 7);
        ASSERT_TRUE(loaded) << loaded.unwrap_err();
        expectSame(loaded.unwrap(), asset);
    }

    /// Each cut keeps a header claiming its length, so decoding the asset, not the length check, must notice. Every
    /// length near the ends is cut, and a sparse prime stride between them, as writing each cut is slow.
    template <typename T> void expectEveryCutRejected(const T &asset) {
        ASSERT_TRUE(writeArtifact(asset, 42, artifact<T>("whole")));
        std::ifstream input(artifact<T>("whole"), std::ios::binary);
        const std::vector<u8> whole((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
        input.close();
        for (usize length = 24; length <= whole.size() + 1;
             length += length < 24 + 256 || length + 16 > whole.size() ? 1 : 13) {
            std::vector<u8> cut(whole.begin(),
                                whole.begin() + static_cast<std::ptrdiff_t>(std::min(length, whole.size())));
            cut.resize(length, 0);
            const u64 body_size = length - 24;
            for (usize byte = 0; byte < 8; ++byte) {
                cut[16 + byte] = static_cast<u8>(body_size >> (8U * byte));
            }
            std::ofstream(artifact<T>("cut"), std::ios::binary | std::ios::trunc)
                .write(reinterpret_cast<const char *>(cut.data()), static_cast<std::streamsize>(cut.size()));
            EXPECT_EQ(readArtifact<T>(artifact<T>("cut")).is_ok(), length == whole.size()) << "cut to " << length;
        }
    }

    std::filesystem::path directory_;
};

TEST_F(ModelArtifactTest, LoadsWhatItWasCookedFromWithoutDerivingAnything) {
    for (const std::string &model : models) {
        SCOPED_TRACE(model);
        const ModelAssets assets = split(model);
        ASSERT_FALSE(assets.meshes.empty());
        for (const auto &[id, mesh] : assets.meshes) {
            SCOPED_TRACE(id.string());
            expectRoundTrip(mesh);
        }
        for (const auto &[id, skeleton] : assets.skeletons) {
            SCOPED_TRACE(id.string());
            expectRoundTrip(skeleton);
        }
        for (const auto &[id, animation] : assets.animations) {
            SCOPED_TRACE(id.string());
            expectRoundTrip(animation);
        }
        expectRoundTrip(assets.prefab);
    }
    expectRoundTrip(leg());
    expectRoundTrip(simulatedLeg());
    const ModelAssets skinned = split(models[1]);
    EXPECT_FALSE(skinned.skeletons.empty());
    EXPECT_FALSE(skinned.animations.empty());
    EXPECT_TRUE(std::any_of(skinned.meshes.begin(), skinned.meshes.end(),
                            [](const auto &mesh) { return mesh.second.skin.has_value(); }));
}

TEST_F(ModelArtifactTest, RejectsAMeshColumnWithoutAValuePerElement) {
    ModelAssets assets = split(models[2]);
    auto mesh = std::find_if(assets.meshes.begin(), assets.meshes.end(), [](const auto &candidate) {
        return render::geometryMesh(candidate.second.geometry)->attributes().has(attributes::material_slot.name);
    });
    ASSERT_NE(mesh, assets.meshes.end());
    render::Geometry &geometry = mesh->second.geometry;
    SurfaceMesh short_slots = *render::geometryMesh(geometry);
    short_slots.attributes().writable(attributes::material_slot).expect("the mesh has slots").get().pop_back();
    geometry.input = render::meshInput(std::make_shared<const SurfaceMesh>(std::move(short_slots)));
    ASSERT_TRUE(writeArtifact(mesh->second, 7, artifact<MeshAsset>("short")));

    auto loaded = readArtifact<MeshAsset>(artifact<MeshAsset>("short"));
    ASSERT_FALSE(loaded);
    EXPECT_NE(loaded.unwrap_err().find("material_slot"), std::string::npos) << loaded.unwrap_err();
}

TEST_F(ModelArtifactTest, RejectsArtifactsOfOtherSourcesOrTypesAndEveryCutOne) {
    const ModelAssets assets = split(models[1]);
    ASSERT_FALSE(assets.meshes.empty());
    ASSERT_FALSE(assets.skeletons.empty());
    ASSERT_FALSE(assets.animations.empty());
    const MeshAsset &mesh = assets.meshes.front().second;
    ASSERT_TRUE(writeArtifact(mesh, 42, artifact<MeshAsset>("hashed")));
    EXPECT_EQ(readArtifactHash<MeshAsset>(artifact<MeshAsset>("hashed")).unwrap(), 42U);
    EXPECT_FALSE(readArtifact<MeshAsset>(artifact<MeshAsset>("hashed"), 43));
    auto other_type = readArtifact<SkeletonAsset>(artifact<MeshAsset>("hashed"));
    ASSERT_FALSE(other_type);
    EXPECT_NE(other_type.unwrap_err().find("not a .cooked.vskeleton artifact"), std::string::npos)
        << other_type.unwrap_err();

    expectEveryCutRejected(mesh);
    expectEveryCutRejected(assets.skeletons.front().second);
    expectEveryCutRejected(leg());
    expectEveryCutRejected(assets.animations.front().second);
    expectEveryCutRejected(assets.prefab);
    expectEveryCutRejected(simulatedLeg());
}

TEST_F(ModelArtifactTest, SimulationMeshesKeepTheirPointsAndCellsAndLoadValid) {
    // Two tets sharing the face (1, 2, 3).
    auto tets = geometry::TetMesh::create({Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(),
                                           Eigen::Vector3d::UnitZ(), Eigen::Vector3d::Ones()},
                                          {{0, 1, 2, 3}, {1, 2, 3, 4}});
    ASSERT_TRUE(tets) << tets.unwrap_err();
    const TetMeshAsset solid{tets.unwrap()};
    ASSERT_TRUE(writeArtifact(solid, 7, artifact<TetMeshAsset>("solid")));
    auto loaded_solid = readArtifact<TetMeshAsset>(artifact<TetMeshAsset>("solid"), 7);
    ASSERT_TRUE(loaded_solid) << loaded_solid.unwrap_err();
    ASSERT_TRUE(loaded_solid.unwrap().mesh);
    EXPECT_EQ(loaded_solid.unwrap().mesh->positions(), solid.mesh->positions());
    EXPECT_EQ(loaded_solid.unwrap().mesh->tets(), solid.mesh->tets());
    EXPECT_EQ(loaded_solid.unwrap().mesh->neighbors(), solid.mesh->neighbors()) << "decoding rebuilds the adjacency";
    EXPECT_TRUE(loaded_solid.unwrap().validate());
    expectEveryCutRejected(solid);

    auto strands =
        geometry::Polyline::create({Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(), Eigen::Vector3d(2.0, 0.0, 0.0),
                                    Eigen::Vector3d::UnitZ(), Eigen::Vector3d(0.0, 1.0, 1.0)},
                                   {0, 3, 5});
    ASSERT_TRUE(strands) << strands.unwrap_err();
    const PolylineAsset rod{strands.unwrap()};
    ASSERT_TRUE(writeArtifact(rod, 7, artifact<PolylineAsset>("rod")));
    auto loaded_rod = readArtifact<PolylineAsset>(artifact<PolylineAsset>("rod"), 7);
    ASSERT_TRUE(loaded_rod) << loaded_rod.unwrap_err();
    ASSERT_TRUE(loaded_rod.unwrap().line);
    EXPECT_EQ(loaded_rod.unwrap().line->positions(), rod.line->positions());
    EXPECT_EQ(loaded_rod.unwrap().line->offsets(), rod.line->offsets());
    expectEveryCutRejected(rod);

    EXPECT_FALSE(writeArtifact(TetMeshAsset{}, 7, artifact<TetMeshAsset>("empty"))) << "an asset holds its mesh";
    EXPECT_FALSE(writeArtifact(PolylineAsset{}, 7, artifact<PolylineAsset>("empty")));
}

} // namespace
} // namespace vernon

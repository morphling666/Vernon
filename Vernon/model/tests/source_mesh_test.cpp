#include "env.h"
#include "geometry/surface_mesh/shapes.h"
#include "model/import/importer.h"
#include "model/mesh_build.h"
#include "model/source_mesh.h"

#include <gtest/gtest.h>

#include <map>

namespace vernon {
namespace {

using geometry::SurfaceMesh;
namespace attributes = geometry::attributes;

/// `mesh` with a skin of as many bones as its joint indices reach when it has joints.
SourceMesh sourceOf(SurfaceMesh mesh) {
    SourceMesh source{std::move(mesh), none};
    if (const auto joints = source.mesh.attributes().get(attributes::joint_indices)) {
        i32 bones = 0;
        for (const Eigen::Vector4i &indices : joints->get()) {
            bones = std::max(bones, indices.maxCoeff() + 1);
        }
        MeshSkin &skin = source.skin.emplace();
        for (i32 bone = 0; bone < bones; ++bone) {
            skin.bones.push_back("bone" + std::to_string(bone));
            skin.inverse_binds.push_back(Eigen::Matrix4d::Identity());
        }
    }
    return source;
}

SourceMesh roundTrip(const SourceMesh &source) {
    auto bytes = encodeSourceBytes(source);
    EXPECT_TRUE(bytes) << bytes.unwrap_err();
    auto decoded = decodeSourceBytes<SourceMesh>(bytes ? bytes.unwrap() : std::string());
    EXPECT_TRUE(decoded) << decoded.unwrap_err();
    return decoded ? std::move(decoded).unwrap() : SourceMesh{};
}

/// Each face's corners from its first as (point, value of `column` at the corner).
template <typename T>
std::vector<std::vector<std::pair<u32, T>>> faceValues(const SurfaceMesh &mesh, const geometry::Attribute<T> &column) {
    const std::vector<T> &values = mesh.attributes().get(column).expect("the column exists").get();
    std::vector<std::vector<std::pair<u32, T>>> faces;
    for (const geometry::FaceIndex face : mesh.faces()) {
        auto &corners = faces.emplace_back();
        for (const geometry::CornerIndex corner : mesh.faceCorners(face)) {
            corners.emplace_back(mesh.cornerPoint(corner).value, values[corner.value]);
        }
    }
    return faces;
}

TEST(SourceMeshTest, ImportedMeshesRoundTripByteForByte) {
    for (const char *model :
         {"assets/tests/models/gltf/cube/cube2.gltf", "assets/tests/models/gltf/simple_skin/scene.gltf",
          "assets/builtin/models/obj/marry/Marry.obj", "assets/tests/models/gltf/vertex_color/vertex_color.gltf"}) {
        auto scene = importFile(vernon_base_dir + model);
        ASSERT_TRUE(scene) << scene.unwrap_err();
        for (const ImportedGeometry &imported : scene.unwrap().meshes) {
            const SourceMesh source = sourceOf(imported.mesh);
            auto first = encodeSourceBytes(source);
            ASSERT_TRUE(first) << model << " " << imported.name << ": " << first.unwrap_err();
            const SourceMesh decoded = roundTrip(source);
            auto second = encodeSourceBytes(decoded);
            ASSERT_TRUE(second) << second.unwrap_err();
            EXPECT_EQ(first.unwrap(), second.unwrap()) << model << " " << imported.name;
            EXPECT_EQ(decoded.mesh.positions(), imported.mesh.positions());
            EXPECT_EQ(decoded.mesh.faceCount(), imported.mesh.faceCount());
            EXPECT_EQ(decoded.mesh.attributes().keys().size(), imported.mesh.attributes().keys().size());
            // What a cook builds from the decoded source draws what the imported mesh draws.
            const auto built = buildGeometry(imported.mesh);
            const auto rebuilt = buildGeometry(decoded.mesh);
            ASSERT_TRUE(built && rebuilt);
            EXPECT_EQ(built.unwrap().sections, rebuilt.unwrap().sections) << model << " " << imported.name;
        }
    }
}

TEST(SourceMeshTest, CornerAndEdgeColumnsLoadOntoTheirElements) {
    SurfaceMesh mesh = geometry::planeMesh(1.0F, 1.0F, 2, 2);
    std::vector<Eigen::Vector2f> uvs;
    for (const geometry::CornerIndex corner : mesh.corners()) {
        uvs.emplace_back(static_cast<f32>(corner.value), static_cast<f32>(mesh.cornerPoint(corner).value));
    }
    mesh.attributes().writable(attributes::uv0).expect("uv0 is a corner column").get() = uvs;
    ASSERT_TRUE(mesh.attributes().add<f32>("crease", geometry::AttributeDomain::Edge));
    std::map<std::pair<u32, u32>, f32> creases;
    std::vector<f32> &edge_values =
        mesh.attributes()
            .writable<f32>(geometry::AttributeKey{"crease", geometry::AttributeDomain::Edge})
            .expect("added")
            .get();
    for (const geometry::EdgeIndex edge : mesh.edges()) {
        const auto [a, b] = mesh.edgePoints()[edge.value];
        edge_values[edge.value] = static_cast<f32>(edge.value) + 0.5F;
        creases[std::minmax(a.value, b.value)] = edge_values[edge.value];
    }
    ASSERT_TRUE(geometry::setMaterialSlotNames(mesh.attributes(), {"left", "right"}));

    const SourceMesh decoded = roundTrip(sourceOf(mesh));
    EXPECT_EQ(faceValues(decoded.mesh, attributes::uv0), faceValues(mesh, attributes::uv0));
    const std::vector<f32> &loaded = decoded.mesh.attributes().get<f32>("crease").expect("kept").get();
    for (const geometry::EdgeIndex edge : decoded.mesh.edges()) {
        const auto [a, b] = decoded.mesh.edgePoints()[edge.value];
        EXPECT_EQ(loaded[edge.value], creases.at(std::minmax(a.value, b.value)));
    }
    EXPECT_EQ(geometry::materialSlotNames(decoded.mesh.attributes()), (geometry::StringList{"left", "right"}));
}

TEST(SourceMeshTest, SkinsRoundTripAndMustMatchTheJoints) {
    SurfaceMesh mesh = geometry::planeMesh();
    mesh.attributes().writable(attributes::joint_indices).expect("joints").get() =
        std::vector<Eigen::Vector4i>(mesh.pointCount(), Eigen::Vector4i(0, 1, 0, 0));
    mesh.attributes().writable(attributes::joint_weights).expect("weights").get() =
        std::vector<Eigen::Vector4f>(mesh.pointCount(), Eigen::Vector4f(0.5F, 0.5F, 0.0F, 0.0F));
    SourceMesh source = sourceOf(mesh);
    source.skin->inverse_binds[1](0, 3) = 2.0;
    const SourceMesh decoded = roundTrip(source);
    ASSERT_TRUE(decoded.skin);
    EXPECT_EQ(decoded.skin->bones, source.skin->bones);
    EXPECT_EQ(decoded.skin->inverse_binds, source.skin->inverse_binds);

    EXPECT_FALSE(encodeSourceBytes(SourceMesh{mesh, none}));
    EXPECT_FALSE(encodeSourceBytes(SourceMesh{geometry::planeMesh(), source.skin}));
    source.skin->inverse_binds.pop_back();
    EXPECT_FALSE(encodeSourceBytes(source));
}

TEST(SourceMeshTest, RejectsWhatItCannotStoreOrRead) {
    SurfaceMesh doubles = geometry::planeMesh();
    ASSERT_TRUE(doubles.attributes().add<f64>("weight", geometry::AttributeDomain::Point));
    auto unstorable = encodeSourceBytes(sourceOf(doubles));
    ASSERT_FALSE(unstorable);
    EXPECT_NE(unstorable.unwrap_err().find("weight"), std::string::npos) << unstorable.unwrap_err();

    const std::string bytes = encodeSourceBytes(sourceOf(geometry::boxMesh())).expect("a box encodes");
    EXPECT_TRUE(decodeSourceBytes<SourceMesh>(bytes));
    std::string magic = bytes;
    magic[0] = 'X';
    EXPECT_FALSE(decodeSourceBytes<SourceMesh>(magic));
    std::string newer = bytes;
    newer[4] = static_cast<char>(SourceType<SourceMesh>::version + 1);
    auto too_new = decodeSourceBytes<SourceMesh>(newer);
    ASSERT_FALSE(too_new);
    EXPECT_NE(too_new.unwrap_err().find("version"), std::string::npos) << too_new.unwrap_err();
    EXPECT_FALSE(decodeSourceBytes<SourceMesh>(bytes.substr(0, bytes.size() - 1)));
    EXPECT_FALSE(decodeSourceBytes<SourceMesh>(bytes + '\0'));
    for (usize cut = source_detail::header_size; cut < bytes.size(); cut += 7) {
        std::string truncated = bytes.substr(0, cut);
        // A truncated body with a header patched to its length still fails cleanly rather than reading past the end.
        const u64 body = cut - source_detail::header_size;
        for (usize byte = 0; byte < 8; ++byte) {
            truncated[8 + byte] = static_cast<char>((body >> (8 * byte)) & 0xFFU);
        }
        EXPECT_FALSE(decodeSourceBytes<SourceMesh>(truncated)) << cut;
    }
}

} // namespace
} // namespace vernon

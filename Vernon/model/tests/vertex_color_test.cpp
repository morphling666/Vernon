#include "env.h"
#include "model/import/importer.h"
#include "render/scene/mesh_geometry.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>

namespace vernon {
namespace {

using geometry::SurfaceMesh;
namespace attributes = geometry::attributes;

ImportedScene imported(const std::filesystem::path &path) {
    auto scene = importFile(path);
    EXPECT_TRUE(scene) << scene.unwrap_err();
    return scene ? std::move(scene).unwrap() : ImportedScene{};
}

const SurfaceMesh &meshNamed(const ImportedScene &scene, const std::string &name) {
    const auto mesh = std::find_if(scene.meshes.begin(), scene.meshes.end(),
                                   [&](const ImportedGeometry &candidate) { return candidate.name == name; });
    EXPECT_NE(mesh, scene.meshes.end()) << name;
    return *render::geometryMesh(mesh == scene.meshes.end() ? scene.meshes.front().geometry : mesh->geometry);
}

/// The colors of the corners at the point at `position`, which must have some.
std::vector<Eigen::Vector4f> colorsAt(const SurfaceMesh &mesh, const Eigen::Vector3f &position) {
    const std::vector<Eigen::Vector4f> &colors = mesh.attributes().get(attributes::color0).expect("colored").get();
    std::vector<Eigen::Vector4f> found;
    for (const geometry::FaceIndex face : mesh.faces()) {
        for (const geometry::CornerIndex corner : mesh.faceCorners(face)) {
            if (mesh.positions()[mesh.cornerPoint(corner).value] == position) {
                found.push_back(colors[corner.value]);
            }
        }
    }
    EXPECT_FALSE(found.empty()) << position.transpose();
    return found;
}

void expectColorAt(const SurfaceMesh &mesh, const Eigen::Vector3f &position, const Eigen::Vector4f &expected) {
    for (const Eigen::Vector4f &color : colorsAt(mesh, position)) {
        EXPECT_TRUE(color.isApprox(expected, 1.0e-6F)) << position.transpose() << ": " << color.transpose();
    }
}

class TemporaryFile {
public:
    TemporaryFile(const std::string &extension, const std::string &contents)
        : path_(std::filesystem::temp_directory_path() /
                ("vernon_vertex_color_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
                 extension)) {
        std::ofstream(path_, std::ios::binary) << contents;
    }
    TemporaryFile(const TemporaryFile &) = delete;
    TemporaryFile &operator=(const TemporaryFile &) = delete;
    TemporaryFile(TemporaryFile &&) = delete;
    TemporaryFile &operator=(TemporaryFile &&) = delete;
    ~TemporaryFile() { std::filesystem::remove(path_); }

    const std::filesystem::path &path() const { return path_; }

private:
    std::filesystem::path path_;
};

TEST(VertexColorTest, GltfColorsOfThreeOrFourComponentsColorTheirCornersAndOthersAreWhite) {
    const ImportedScene scene = imported(vernon_base_dir + "assets/tests/models/gltf/vertex_color/vertex_color.gltf");
    const SurfaceMesh &quad = meshNamed(scene, "quad");
    expectColorAt(quad, {0, 0, 0}, {1, 0, 0, 1});
    expectColorAt(quad, {1, 0, 0}, {0, 1, 0, 128.0F / 255.0F});
    expectColorAt(quad, {1, 1, 0}, {0, 0, 1, 1});
    expectColorAt(quad, {0, 1, 0}, {1, 1, 1, 0});
    for (const Eigen::Vector3f &uncolored :
         {Eigen::Vector3f(2, 0, 0), Eigen::Vector3f(3, 0, 0), Eigen::Vector3f(2, 1, 0)}) {
        expectColorAt(quad, uncolored, Eigen::Vector4f::Ones());
    }
    const SurfaceMesh &triangle = meshNamed(scene, "triangle");
    expectColorAt(triangle, {0, 0, 1}, {0.25F, 0.5F, 0.75F, 1});
    expectColorAt(triangle, {1, 0, 1}, {1, 0, 0.5F, 1});
    expectColorAt(triangle, {0, 1, 1}, {0, 1, 0, 1});
}

TEST(VertexColorTest, ObjColorsFollowTheirPositionsAndAWeightIsNoColor) {
    const TemporaryFile obj(".obj", "v 0 0 0 1 0 0\n"
                                    "v 1 0 0 0 1 0\n"
                                    "v 0 1 0 0 0 1\n"
                                    "v 1 1 0 0.5\n"
                                    "f 1 2 3\n"
                                    "f 2 4 3\n");
    const ImportedScene scene = imported(obj.path());
    ASSERT_EQ(scene.meshes.size(), 1U);
    const SurfaceMesh &mesh = *render::geometryMesh(scene.meshes.front().geometry);
    expectColorAt(mesh, {0, 0, 0}, {1, 0, 0, 1});
    expectColorAt(mesh, {1, 0, 0}, {0, 1, 0, 1});
    expectColorAt(mesh, {0, 1, 0}, {0, 0, 1, 1});
    expectColorAt(mesh, {1, 1, 0}, Eigen::Vector4f::Ones());

    const ImportedScene plain = imported(vernon_base_dir + "assets/builtin/models/obj/marry/Marry.obj");
    for (const ImportedGeometry &uncolored : plain.meshes) {
        EXPECT_FALSE(render::geometryMesh(uncolored.geometry)->attributes().has(attributes::color0.name))
            << uncolored.name;
    }
}

TEST(VertexColorTest, AssimpColorsColorTheirCorners) {
    const TemporaryFile ply(".ply", "ply\n"
                                    "format ascii 1.0\n"
                                    "element vertex 3\n"
                                    "property float x\n"
                                    "property float y\n"
                                    "property float z\n"
                                    "property uchar red\n"
                                    "property uchar green\n"
                                    "property uchar blue\n"
                                    "property uchar alpha\n"
                                    "element face 1\n"
                                    "property list uchar int vertex_indices\n"
                                    "end_header\n"
                                    "0 0 0 255 0 0 255\n"
                                    "1 0 0 0 255 0 255\n"
                                    "0 1 0 0 0 255 0\n"
                                    "3 0 1 2\n");
    const ImportedScene scene = imported(ply.path());
    ASSERT_EQ(scene.meshes.size(), 1U);
    const SurfaceMesh &mesh = *render::geometryMesh(scene.meshes.front().geometry);
    expectColorAt(mesh, {0, 0, 0}, {1, 0, 0, 1});
    expectColorAt(mesh, {1, 0, 0}, {0, 1, 0, 1});
    expectColorAt(mesh, {0, 1, 0}, {0, 0, 1, 0});
}

} // namespace
} // namespace vernon

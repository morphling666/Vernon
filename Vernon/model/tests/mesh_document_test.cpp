#include "geometry/surface_mesh/shapes.h"
#include "model/mesh_build.h"
#include "model/mesh_document.h"
#include "render/scene/mesh_geometry.h"

#include <gtest/gtest.h>

namespace vernon {
namespace {

namespace attributes = geometry::attributes;

nlohmann::json document() {
    return {{"schema_version", 1},
            {"type", "mesh"},
            {"id", "tests/meshes/body"},
            {"source", "body.vmesh"},
            {"materials", {{"skin", "materials/skin"}, {"1", "materials/cloth"}}},
            {"build", {{"crease_angle", 30.0}}}};
}

TEST(MeshDocumentTest, ParsesAndWritesItsKeys) {
    auto parsed = MeshDocument::parse(document());
    ASSERT_TRUE(parsed) << parsed.unwrap_err();
    const MeshDocument &mesh = parsed.unwrap();
    EXPECT_EQ(mesh.id.string(), "tests/meshes/body");
    EXPECT_EQ(mesh.source, std::filesystem::path("body.vmesh"));
    EXPECT_EQ(mesh.materials.at("skin").string(), "materials/skin");
    EXPECT_EQ(mesh.build.crease_angle, 30.0);
    EXPECT_EQ(nlohmann::json(mesh.json()), document());

    nlohmann::json plain = document();
    plain.erase("materials");
    plain.erase("build");
    auto defaults = MeshDocument::parse(plain);
    ASSERT_TRUE(defaults) << defaults.unwrap_err();
    EXPECT_EQ(defaults.unwrap().build, MeshBuildSettings{});
    // Defaults are not written, so a document states only what differs.
    EXPECT_EQ(nlohmann::json(defaults.unwrap().json()), plain);
}

TEST(MeshDocumentTest, RejectsWhatItDoesNotDescribe) {
    const auto rejects = [](const std::function<void(nlohmann::json &)> &edit) {
        nlohmann::json json = document();
        edit(json);
        return !MeshDocument::parse(json);
    };
    EXPECT_TRUE(rejects([](nlohmann::json &json) { json["skeleton"] = "tests/skeleton"; }));
    EXPECT_TRUE(rejects([](nlohmann::json &json) { json["source"] = "../body.vmesh"; }));
    EXPECT_TRUE(rejects([](nlohmann::json &json) { json["source"] = "/body.vmesh"; }));
    EXPECT_TRUE(rejects([](nlohmann::json &json) { json["source"] = "body.obj"; }));
    EXPECT_TRUE(rejects([](nlohmann::json &json) { json["source"] = "body.cooked.vmesh.bak"; }));
    EXPECT_TRUE(rejects([](nlohmann::json &json) { json["materials"]["skin"] = 3; }));
    EXPECT_TRUE(rejects([](nlohmann::json &json) { json["build"]["crease_angle"] = 270; }));
    EXPECT_TRUE(rejects([](nlohmann::json &json) { json["build"]["tangents"] = "mikktspace"; }));
    EXPECT_TRUE(rejects([](nlohmann::json &json) { json["schema_version"] = 2; }));
}

SourceMesh slottedBox() {
    geometry::SurfaceMesh box = geometry::boxMesh();
    std::vector<u32> &slots = box.attributes().writable(attributes::material_slot).expect("slots").get();
    for (usize face = 0; face < slots.size(); ++face) {
        slots[face] = face < 3 ? 0U : 1U;
    }
    geometry::setMaterialSlotNames(box.attributes(), {"skin"}).expect("names are a mesh column");
    return {std::move(box), none};
}

TEST(MeshDocumentTest, CooksTheSourceWithItsSlotsAndBuildSettings) {
    MeshDocument mesh = MeshDocument::parse(document()).expect("parses");
    mesh.build = {};
    const SourceMesh source = slottedBox();
    auto cooked = cookMesh(mesh, source);
    ASSERT_TRUE(cooked) << cooked.unwrap_err();
    EXPECT_EQ(cooked.unwrap().materials.at(0).string(), "materials/skin");
    EXPECT_EQ(cooked.unwrap().materials.at(1).string(), "materials/cloth");
    EXPECT_FALSE(cooked.unwrap().skin);
    // The default settings build what every other producer of mesh assets builds.
    const render::Geometry built = buildGeometry(source.mesh).expect("the box builds");
    EXPECT_EQ(cooked.unwrap().geometry.sections, built.sections);
    const auto normals = [](const render::Geometry &geometry) {
        return render::geometryMesh(geometry)->attributes().get(attributes::normal).expect("built normals").get();
    };
    EXPECT_EQ(normals(cooked.unwrap().geometry), normals(built));

    mesh.build.crease_angle = 180.0;
    auto smooth = cookMesh(mesh, source);
    ASSERT_TRUE(smooth) << smooth.unwrap_err();
    EXPECT_NE(normals(smooth.unwrap().geometry), normals(built));

    mesh.materials.emplace("lid", asset::AssetId("materials/lid"));
    auto unknown = cookMesh(mesh, source);
    ASSERT_FALSE(unknown);
    EXPECT_NE(unknown.unwrap_err().find("lid"), std::string::npos) << unknown.unwrap_err();
    mesh.materials.erase("lid");
    mesh.materials.emplace("0", asset::AssetId("materials/again"));
    EXPECT_FALSE(cookMesh(mesh, source));
}

} // namespace
} // namespace vernon

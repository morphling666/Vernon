#include "env.h"
#include "geometry/algorithm/quadric_error_metric.h"
#include "scene/object_loader.h"
#include "tests/common.h"

#include <array>

using namespace vernon;

class ObjectLoaderTest : public AppTestEnvironment {};

TEST_F(ObjectLoaderTest, LoadsAComponentPerObjectWithItsMtlMaterial) {
    const std::string path = vernon_base_dir + "assets/builtin/models/obj/marry/Marry.obj";
    Object object;
    auto loaded = ObjectLoader(path).loadMeshComponents(object);
    ASSERT_TRUE(loaded) << loaded.unwrap_err();
    const std::vector<MeshComponent *> &components = loaded.unwrap();
    ASSERT_EQ(components.size(), 2U);
    EXPECT_EQ(components[0]->name(), "文本");
    EXPECT_EQ(components[1]->name(), "Body_MC003_Kozakura_Mari_face");

    const std::array<std::string, 2> materials{"材质", "MC003_Kozakura_Mari"};
    for (usize index = 0; index < components.size(); ++index) {
        const MeshComponent &component = *components[index];
        EXPECT_FALSE(component.document());
        const MeshRow &row = component.mesh().row().unwrap().get();
        EXPECT_EQ(geometry::materialSlotNames(row.value.mesh->attributes()),
                  std::vector<std::string>{materials[index]});
        ASSERT_EQ(row.value.sections.size(), 1U);
        EXPECT_EQ(row.value.sections.front().slot, 0U);
        const auto material = component.materials().find(0);
        ASSERT_NE(material, component.materials().end());
        EXPECT_NE(material->second, nullptr);
    }
}

TEST_F(ObjectLoaderTest, KeptDocumentSimplifiesThroughEdit) {
    const std::string path = vernon_base_dir + "assets/tests/models/obj/bunny/bunny.obj";
    Object object;
    auto loaded = ObjectLoader(path).loadMeshComponents(object, MeshDocument::Keep);
    ASSERT_TRUE(loaded) << loaded.unwrap_err();
    ASSERT_EQ(loaded.unwrap().size(), 1U);
    MeshComponent &component = *loaded.unwrap().front();
    ASSERT_TRUE(component.document());
    const usize points = component.mesh().row().unwrap().get().value.mesh->pointCount();

    constexpr usize target_faces = 10;
    auto edited = component.edit([&](geometry::SurfaceMesh &mesh) -> Result<Unit, std::string> {
        geometry::QuadricErrorMetric(mesh).simplifyToFaceCount(target_faces);
        return Ok(unit);
    });
    ASSERT_TRUE(edited) << edited.unwrap_err();
    const geometry::SurfaceMesh &document = component.document().unwrap().get();
    EXPECT_LE(document.faceCount(), target_faces);
    auto valid = document.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();
    EXPECT_LT(component.mesh().row().unwrap().get().value.mesh->pointCount(), points);
}

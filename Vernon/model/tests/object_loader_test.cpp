#include "env.h"
#include "model/import/object_loader.h"
#include "model/mesh_build.h"
#include "render/scene/mesh_geometry.h"
#include "testing/common.h"

#include <array>

using namespace vernon;

class ObjectLoaderTest : public AppTestEnvironment {};

TEST_F(ObjectLoaderTest, ImportsARendererPerObjectWithItsMtlMaterial) {
    const std::string path = vernon_base_dir + "assets/builtin/models/obj/marry/Marry.obj";
    auto loaded = importObj(path);
    ASSERT_TRUE(loaded) << loaded.unwrap_err();
    const ImportedScene &scene = loaded.unwrap();
    ASSERT_EQ(scene.nodes.size(), 1U);
    EXPECT_EQ(scene.nodes[0].name, "Marry");
    EXPECT_FALSE(scene.nodes[0].parent);
    const std::vector<ImportedRenderer> &renderers = scene.nodes[0].renderers;
    ASSERT_EQ(renderers.size(), 2U);
    EXPECT_EQ(renderers[0].name, "文本");
    EXPECT_EQ(renderers[1].name, "Body_MC003_Kozakura_Mari_face");

    const std::array<std::string, 2> materials{"材质", "MC003_Kozakura_Mari"};
    for (usize index = 0; index < renderers.size(); ++index) {
        const ImportedRenderer &renderer = renderers[index];
        ASSERT_LT(renderer.mesh, scene.meshes.size());
        const render::Geometry geometry = buildGeometry(scene.meshes[renderer.mesh].mesh).expect("the mesh builds");
        EXPECT_EQ(geometry::materialSlotNames(render::geometryMesh(geometry)->attributes()),
                  std::vector<std::string>{materials[index]});
        ASSERT_EQ(geometry.sections.size(), 1U);
        EXPECT_EQ(geometry.sections.front().slot, 0U);
        const auto material = renderer.materials.find(0);
        ASSERT_NE(material, renderer.materials.end());
        ASSERT_LT(material->second, scene.materials.size());
        EXPECT_EQ(scene.materials[material->second].name, materials[index]);
        EXPECT_FALSE(renderer.skin);
    }
}

#include "env.h"
#include "scene/object_loader.h"
#include "tests/common.h"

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
        const MeshRow &row = renderer.mesh.row().unwrap().get();
        EXPECT_EQ(geometry::materialSlotNames(row.value.mesh->attributes()),
                  std::vector<std::string>{materials[index]});
        ASSERT_EQ(row.value.sections.size(), 1U);
        EXPECT_EQ(row.value.sections.front().slot, 0U);
        const auto material = renderer.materials.find(0);
        ASSERT_NE(material, renderer.materials.end());
        EXPECT_NE(material->second, nullptr);
        EXPECT_FALSE(renderer.skin);
    }
}

#include "env.h"
#include "scene/gltf.h"
#include <gtest/gtest.h>

using namespace vernon;

TEST(GLTFTest, GLTFLoad) {
    GLTFParser parser(vernon_base_dir + "assets/builtin/models/gltf/cave/cave.gltf");
    EXPECT_FALSE(parser.data().gltfNode.empty());
}

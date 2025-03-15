#include "scene/gltf.h"
#include <gtest/gtest.h>
using namespace std;
using namespace vernon;

TEST(GLTFTest, GLTFLoad) {
    GLTF gltf;
    gltf.loadGLTF(vernon_base_dir + "assets/models/cave/cave.gltf");
}

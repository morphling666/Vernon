#include "scene/gltf.h"
#include <gtest/gtest.h>
using namespace std;
using namespace Vernon;

class GLTFTest : public testing::Test {
protected:
    // You can remove any or all of the following functions if their bodies would
    // be empty.

    GLTFTest() {}
    GLTF gltf;
};

TEST_F(GLTFTest, GLTFLoad) {
    string name = vernon_base_dir + "assets/models/cave/cave.gltf";
    gltf.loadGLTF(name);
}

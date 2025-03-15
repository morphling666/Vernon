#include "env.h"
#include "scene/object_loader.h"
#include "tests/common.h"
using namespace vernon;

class ObjectLoaderTest : public AppTestEnvironment {};

TEST_F(ObjectLoaderTest, LoadMesh) {
    // std::string name = vernon_base_dir + "assets/models/Balls.obj";
    std::string name = vernon_base_dir + "assets/models/mary/Marry.obj";
    ObjectLoader obj_loader(name);
    std::shared_ptr<Object> object = std::make_shared<Object>();
    obj_loader >> *object;
    EXPECT_EQ(object->geometries().size(), 2);
    object->geometries().visit([](auto &&arg) {
        if (auto mesh = dynamic_cast<geometry::SurfaceMesh *>(arg)) {
            std::cout << "vertex size=" << mesh->vertexNum() << std::endl;
            std::cout << "edge size=" << mesh->edgeNum() << std::endl;
            std::cout << "face size=" << mesh->faceNum() << std::endl;
        }
    });
}
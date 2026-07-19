#include "env.h"
#include "geometry/algorithm/quadric_error_metric.h"
#include "geometry/surface_mesh/surface_mesh.h"
#include "scene/object_loader.h"
#include "tests/common.h"
#include <type_traits>

using namespace vernon;

class ObjectLoaderTest : public AppTestEnvironment {};

TEST_F(ObjectLoaderTest, LoadMesh) {
    // std::string name = vernon_base_dir + "assets/models/Balls.obj";
    std::string name = vernon_base_dir + "assets/builtin/models/obj/marry/Marry.obj";
    ObjectLoader obj_loader(name);
    std::shared_ptr<Object> object = std::make_shared<Object>();
    obj_loader.loadMeshComponents<DeformableMesh>(*object);
    EXPECT_EQ(object->geometries().size(), 2);
    object->geometries().visit([](auto &&arg) {
        auto mesh = arg->getMesh();
        auto *desc = mesh->immutableDescriptor();
        // mesh should be baked
        EXPECT_TRUE(desc == nullptr);
    });
}

TEST_F(ObjectLoaderTest, SimplifyMesh) {
    std::string name = vernon_base_dir + "assets/tests/models/obj/bunny/bunny.obj";
    ObjectLoader obj_loader(name);
    std::shared_ptr<Object> object = std::make_shared<Object>();
    obj_loader.loadMeshComponents<EditableMesh>(*object);
    EXPECT_EQ(object->geometries().size(), 1);
    object->geometries().visit([](auto &&geo) {
        auto mesh = geo->getMesh();
        auto *desc = mesh->immutableDescriptor();
        // mesh should be baked
        EXPECT_TRUE(desc != nullptr);
        using GeoTy = std::remove_const_t<std::decay_t<decltype(geo)>>;
        if constexpr (std::is_same_v<GeoTy, EditableMeshComponent *>) {
            int target_face_count = 10;
            geo->simplifyToFaceCount(target_face_count);
            EXPECT_LE(desc->faceNum(), target_face_count);
            EXPECT_EQ(desc->topo().validate(), "");
        }
    });
}
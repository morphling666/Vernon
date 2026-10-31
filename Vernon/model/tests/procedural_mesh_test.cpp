#include "model/procedural_mesh.h"

#include "world/owned_by.h"

#include <gtest/gtest.h>

#include <limits>

namespace vernon {
namespace {

TEST(ProceduralMeshTest, EveryShapeGeneratesFromItsDefaults) {
    for (const MeshShape shape :
         {MeshShape::Plane, MeshShape::Box, MeshShape::Sphere, MeshShape::Cylinder, MeshShape::Cone, MeshShape::Capsule,
          MeshShape::Torus, MeshShape::Arrow, MeshShape::DoubleArrow}) {
        auto surface = generate(proceduralMesh(shape));
        ASSERT_TRUE(surface) << static_cast<u32>(shape) << ": " << surface.unwrap_err();
        EXPECT_GT(surface.unwrap().faceCount(), 0U) << static_cast<u32>(shape);
    }
}

TEST(ProceduralMeshTest, ParametersMustFitTheShape) {
    EXPECT_EQ(generate({MeshShape::Box, {1.0F, 1.0F}}).unwrap_err(), "the shape takes 3 parameters, not 2");
    EXPECT_EQ(generate({MeshShape::Sphere, {0.0F}}).unwrap_err(), "parameter 0 is not finite and positive");
    EXPECT_EQ(generate({MeshShape::Sphere, {std::numeric_limits<f32>::quiet_NaN()}}).unwrap_err(),
              "parameter 0 is not finite and positive");
    EXPECT_EQ(generate({MeshShape::Torus, {0.5F, 0.5F}}).unwrap_err(),
              "the inner radius is not below the outer radius");
    EXPECT_EQ(generate({static_cast<MeshShape>(42), {}}).unwrap_err(), "42 is no mesh shape");
}

TEST(ProceduralMeshTest, OnlyRecordsWithoutGeometryAreBuilt) {
    world::World world;
    const world::Entity owner = world.create();
    const Mesh built = spawnProceduralMesh(world, "box", owner, proceduralMesh(MeshShape::Box)).unwrap();
    EXPECT_EQ(world.get<ProceduralMesh>(built.entity())->get().shape, MeshShape::Box);
    EXPECT_EQ(world.get<world::OwnedBy>(built.entity())->get().owner, owner);
    EXPECT_FALSE(spawnProceduralMesh(world, "box", owner, {MeshShape::Box, {}}));

    const world::Entity loaded = world.create();
    ASSERT_TRUE(world.set(loaded, ProceduralMesh{MeshShape::Sphere, {2.0F}}));
    ASSERT_TRUE(world.set(built.entity(), ProceduralMesh{MeshShape::Sphere, {2.0F}}));
    ASSERT_TRUE(buildProceduralMeshes(world));
    EXPECT_FLOAT_EQ(Mesh::cast(world, loaded).unwrap().geometry().bounds.maxVertex().x(), 2.0F);
    EXPECT_FLOAT_EQ(built.geometry().bounds.maxVertex().x(), 0.5F);

    const world::Entity broken = world.create();
    ASSERT_TRUE(world.set(broken, ProceduralMesh{MeshShape::Sphere, {}}));
    EXPECT_EQ(buildProceduralMeshes(world).unwrap_err(),
              "entity " + std::to_string(*world.id(broken)) +
                  ": vernon:ProceduralMesh: the shape takes 1 parameter, not 0");
}

} // namespace
} // namespace vernon
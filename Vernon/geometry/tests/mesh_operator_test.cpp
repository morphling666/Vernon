#include "geometry/algorithm/compute_normals.h"
#include "geometry/algorithm/generate_tangents.h"
#include "geometry/algorithm/unwrap_uvs.h"
#include "geometry/surface_mesh/mesh_operator.h"
#include "mesh_fixtures.h"
#include <gtest/gtest.h>

using namespace vernon;
using namespace vernon::geometry;

namespace {

AttributeKey point(const std::string &name) { return {name, AttributeDomain::Point}; }

enum class Behaviour : u8 {
    Honest,
    // declares its writes without producing them
    Liar,
    // produces its writes, then fails
    Failing,
};

/// Writes zero-filled f32 point attributes.
class FakeOperator final : public MeshOperator {
public:
    FakeOperator(std::string name, std::vector<AttributeKey> reads, std::vector<AttributeKey> writes,
                 Behaviour behaviour, bool navigates)
        : name_(std::move(name)), reads_(std::move(reads)), writes_(std::move(writes)), behaviour_(behaviour),
          navigates_(navigates) {}

    std::string name() const override { return name_; }
    std::vector<AttributeKey> reads() const override { return reads_; }
    std::vector<AttributeKey> writes() const override { return writes_; }
    bool navigatesAdjacency() const override { return navigates_; }
    Result<Unit, std::string> run(SurfaceMesh &mesh) const override {
        if (navigates_ && !mesh.radialEdgeAdjacency()) {
            return Err(std::string("no adjacency"));
        }
        if (behaviour_ == Behaviour::Liar) {
            return Ok(unit);
        }
        for (const AttributeKey &key : writes_) {
            auto written = mesh.attributes().writable<f32>(key);
            if (!written) {
                return Err(std::move(written).unwrap_err());
            }
        }
        if (behaviour_ == Behaviour::Failing) {
            return Err(std::string("failed after writing"));
        }
        return Ok(unit);
    }

private:
    std::string name_;
    std::vector<AttributeKey> reads_;
    std::vector<AttributeKey> writes_;
    Behaviour behaviour_;
    bool navigates_;
};

std::shared_ptr<const MeshOperator> fake(std::string name, std::vector<AttributeKey> reads,
                                         std::vector<AttributeKey> writes, Behaviour behaviour = Behaviour::Honest,
                                         bool navigates = false) {
    return std::make_shared<FakeOperator>(std::move(name), std::move(reads), std::move(writes), behaviour, navigates);
}

std::vector<std::string> names(const std::vector<std::shared_ptr<const MeshOperator>> &plan) {
    std::vector<std::string> result;
    for (const auto &op : plan) {
        result.push_back(op->name());
    }
    return result;
}

void movePoint(SurfaceMesh &mesh) {
    ASSERT_TRUE(mesh.attributes().set(attributes::position, 0, Eigen::Vector3f(0, 0, 1)));
}

} // namespace

TEST(MeshOperatorRegistryTest, PlansProducersBeforeTheirConsumers) {
    MeshOperatorRegistry registry;
    ASSERT_TRUE(registry.add(fake("C", {point("b"), point("a")}, {point("c")})));
    ASSERT_TRUE(registry.add(fake("B", {point("a")}, {point("b")})));
    ASSERT_TRUE(registry.add(fake("A", {point("position")}, {point("a")})));
    SurfaceMesh mesh;

    auto plan = registry.plan(mesh, {{point("c"), "material"}, {point("a"), "material"}});

    ASSERT_TRUE(plan) << plan.unwrap_err();
    EXPECT_EQ(names(plan.unwrap()), (std::vector<std::string>{"A", "B", "C"}));
}

TEST(MeshOperatorRegistryTest, SkipsAttributesTheMeshAlreadyHolds) {
    MeshOperatorRegistry registry;
    ASSERT_TRUE(registry.add(fake("B", {point("a")}, {point("b")})));
    ASSERT_TRUE(registry.add(fake("A", {}, {point("a")})));
    SurfaceMesh mesh;
    ASSERT_TRUE(mesh.attributes().add<f32>("a", AttributeDomain::Point));

    auto plan = registry.plan(mesh, {{point("b"), "material"}});

    ASSERT_TRUE(plan) << plan.unwrap_err();
    EXPECT_EQ(names(plan.unwrap()), (std::vector<std::string>{"B"}));
}

TEST(MeshOperatorRegistryTest, RejectsASecondProducer) {
    MeshOperatorRegistry registry;
    ASSERT_TRUE(registry.add(fake("A", {}, {point("a")})));

    auto added = registry.add(fake("Other", {}, {point("a")}));

    ASSERT_FALSE(added);
    EXPECT_NE(added.unwrap_err().find("both produce"), std::string::npos) << added.unwrap_err();
}

TEST(MeshOperatorRegistryTest, NamesTheAttributeNobodyProducesAndWhoNeedsIt) {
    MeshOperatorRegistry registry;
    ASSERT_TRUE(registry.add(fake("B", {point("a")}, {point("b")})));
    SurfaceMesh mesh;

    auto plan = registry.plan(mesh, {{point("b"), "skinned geometry"}});

    ASSERT_FALSE(plan);
    EXPECT_NE(plan.unwrap_err().find("'a'"), std::string::npos) << plan.unwrap_err();
    EXPECT_NE(plan.unwrap_err().find("B needs"), std::string::npos) << plan.unwrap_err();
}

TEST(MeshOperatorRegistryTest, RejectsCyclicDependencies) {
    MeshOperatorRegistry registry;
    ASSERT_TRUE(registry.add(fake("A", {point("b")}, {point("a")})));
    ASSERT_TRUE(registry.add(fake("B", {point("a")}, {point("b")})));
    SurfaceMesh mesh;

    auto plan = registry.plan(mesh, {{point("a"), "material"}});

    ASSERT_FALSE(plan);
    EXPECT_NE(plan.unwrap_err().find("its own output"), std::string::npos) << plan.unwrap_err();
}

TEST(MeshOperatorRegistryTest, RejectsAnAttributeOnAnotherDomain) {
    MeshOperatorRegistry registry;
    ASSERT_TRUE(registry.add(std::make_shared<ComputeNormals>(0.5F)));
    SurfaceMesh mesh = fixtures::grid(2);
    ASSERT_TRUE(mesh.attributes().add<Eigen::Vector3f>(attributes::normal.name, AttributeDomain::Point));

    auto plan = registry.plan(mesh, {{attributes::normal.key(), "lit material"}});

    ASSERT_FALSE(plan);
    EXPECT_NE(plan.unwrap_err().find("another domain"), std::string::npos) << plan.unwrap_err();
}

TEST(MeshOperatorRegistryTest, ResolveRejectsAnOperatorThatSkipsItsDeclaredWrite) {
    MeshOperatorRegistry registry;
    ASSERT_TRUE(registry.add(fake("Liar", {}, {point("a")}, Behaviour::Liar)));
    SurfaceMesh mesh;

    auto resolved = registry.resolve(mesh, {{point("a"), "material"}});

    ASSERT_FALSE(resolved);
    EXPECT_NE(resolved.unwrap_err().find("did not produce"), std::string::npos) << resolved.unwrap_err();
}

TEST(MeshOperatorRegistryTest, ResolveRemovesTheOutputsOfAFailedOperator) {
    MeshOperatorRegistry registry;
    ASSERT_TRUE(registry.add(fake("Failing", {}, {point("a")}, Behaviour::Failing)));
    SurfaceMesh mesh;

    auto resolved = registry.resolve(mesh, {{point("a"), "material"}});

    ASSERT_FALSE(resolved);
    EXPECT_FALSE(mesh.attributes().has("a"));
}

TEST(MeshOperatorRegistryTest, ResolvedOutputsAreDerivedAndReplannedWhenTheirInputsChange) {
    MeshOperatorRegistry registry;
    ASSERT_TRUE(registry.add(fake("A", {attributes::position.key()}, {point("a")})));
    ASSERT_TRUE(registry.add(fake("B", {point("a")}, {point("b")})));
    SurfaceMesh mesh = fixtures::grid(1);
    ASSERT_TRUE(registry.resolve(mesh, {{point("b"), "material"}}));
    EXPECT_TRUE(mesh.attributes().isDerived("a"));
    EXPECT_TRUE(mesh.attributes().isDerived("b"));
    EXPECT_TRUE(registry.plan(mesh, {{point("b"), "material"}}).unwrap().empty());

    movePoint(mesh);

    // b's own input is unchanged, but it is computed from a, which is now stale.
    EXPECT_FALSE(mesh.attributes().isFresh("b"));
    auto plan = registry.plan(mesh, {{point("b"), "material"}});
    ASSERT_TRUE(plan) << plan.unwrap_err();
    EXPECT_EQ(names(plan.unwrap()), (std::vector<std::string>{"A", "B"}));
}

TEST(MeshOperatorRegistryTest, TopologyEditsMakeDerivedOutputsStale) {
    MeshOperatorRegistry registry;
    ASSERT_TRUE(registry.add(fake("A", {}, {point("a")})));
    SurfaceMesh mesh = fixtures::grid(1);
    ASSERT_TRUE(registry.resolve(mesh, {{point("a"), "material"}}));

    mesh.removeFace(FaceIndex(0), SurfaceMesh::Dangling::Keep).expect("existing face");

    EXPECT_FALSE(mesh.attributes().isFresh("a"));
}

TEST(MeshOperatorRegistryTest, AUserWriteTurnsADerivedOutputIntoASource) {
    MeshOperatorRegistry registry;
    ASSERT_TRUE(registry.add(fake("A", {attributes::position.key()}, {point("a")})));
    SurfaceMesh mesh = fixtures::grid(1);
    ASSERT_TRUE(registry.resolve(mesh, {{point("a"), "material"}}));

    ASSERT_TRUE(mesh.attributes().set(Attribute<f32>{"a", AttributeDomain::Point}, 0, 2.0F));
    movePoint(mesh);

    EXPECT_FALSE(mesh.attributes().isDerived("a"));
    EXPECT_TRUE(registry.plan(mesh, {{point("a"), "material"}}).unwrap().empty());
}

TEST(MeshOperatorRegistryTest, ResolveBuildsTheAdjacencyOnlyForTheRun) {
    MeshOperatorRegistry registry;
    ASSERT_TRUE(registry.add(fake("Navigating", {}, {point("a")}, Behaviour::Honest, true)));
    SurfaceMesh released = fixtures::grid(1);
    SurfaceMesh kept = fixtures::grid(1);
    kept.buildRadialEdgeAdjacency();

    ASSERT_TRUE(registry.resolve(released, {{point("a"), "material"}}));
    ASSERT_TRUE(registry.resolve(kept, {{point("a"), "material"}}));

    EXPECT_FALSE(released.hasRadialEdgeAdjacency());
    EXPECT_TRUE(kept.hasRadialEdgeAdjacency());
}

TEST(MeshOperatorRegistryTest, ResolvesTangentsThroughNormalsAndUvs) {
    MeshOperatorRegistry registry;
    ASSERT_TRUE(registry.add(std::make_shared<GenerateTangents>()));
    ASSERT_TRUE(registry.add(std::make_shared<UnwrapUVs>()));
    ASSERT_TRUE(registry.add(std::make_shared<ComputeNormals>(0.5F)));
    SurfaceMesh mesh = fixtures::loadTestObj("nefertiti_face/Nefertiti_face.obj");

    auto resolved = registry.resolve(mesh, {{attributes::tangent.key(), "normal mapping"}});

    ASSERT_TRUE(resolved) << resolved.unwrap_err();
    const auto &normals = mesh.attributes().get(attributes::normal).unwrap().get();
    const auto &tangents = mesh.attributes().get(attributes::tangent).unwrap().get();
    for (CornerIndex corner : mesh.corners()) {
        const Eigen::Vector3f tangent = tangents[corner.value].head<3>();
        EXPECT_NEAR(tangent.norm(), 1.0F, 1e-4F);
        EXPECT_NEAR(tangent.dot(normals[corner.value]), 0.0F, 1e-4F);
        EXPECT_EQ(std::abs(tangents[corner.value].w()), 1.0F);
    }
}

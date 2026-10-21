#include "geometry/surface_mesh/surface_mesh.h"
#include "mesh_fixtures.h"
#include <gtest/gtest.h>

using namespace vernon;
using namespace vernon::geometry;

namespace {

const Attribute<f32> weight{"weight", AttributeDomain::Point};
const Attribute<f32> shade{"shade", AttributeDomain::Corner};

SurfaceMesh weightedGrid(u32 cells) {
    SurfaceMesh mesh = fixtures::grid(cells);
    mesh.attributes().add(weight).expect("new attribute");
    return mesh;
}

const std::vector<f32> &weights(const SurfaceMesh &mesh) { return mesh.attributes().get(weight).unwrap().get(); }

/// produces `shade` from positions as a mesh operator would
void produceShade(SurfaceMesh &mesh, f32 value) {
    MeshAttributes::Production production = mesh.attributes().produce({shade.key()}, {attributes::position.key()});
    auto &shades = mesh.attributes().writable(shade).unwrap().get();
    std::fill(shades.begin(), shades.end(), value);
    production.commit();
}

Result<MeshChange, std::string> recordWeight(SurfaceMesh &mesh, u32 point, f32 value) {
    return mesh.record([&](SurfaceMesh &edited) { return edited.attributes().set(weight, point, value); });
}

} // namespace

TEST(MeshAttributesTest, CopiesShareColumnsUntilEitherSideWrites) {
    SurfaceMesh mesh = weightedGrid(2);
    SurfaceMesh copy = mesh;
    EXPECT_EQ(&weights(copy), &weights(mesh));
    EXPECT_EQ(&copy.positions(), &mesh.positions());

    ASSERT_TRUE(copy.attributes().set(weight, 4, 2.0F));

    EXPECT_NE(&weights(copy), &weights(mesh));
    EXPECT_EQ(weights(copy)[4], 2.0F);
    EXPECT_EQ(weights(mesh)[4], 0.0F);
    // Only the written column was copied.
    EXPECT_EQ(&copy.positions(), &mesh.positions());
}

TEST(MeshAttributesTest, ChangedSinceReportsTheWrittenRanges) {
    SurfaceMesh mesh = weightedGrid(2);
    const u64 start = mesh.attributes().revision(weight.name);

    ASSERT_TRUE(mesh.attributes().set(weight, 1, 1.0F));
    ASSERT_TRUE(mesh.attributes().setRange(weight, 3, {1.0F, 1.0F}));
    ASSERT_TRUE(mesh.attributes().set(weight, {7, 8}, {1.0F, 1.0F}));

    EXPECT_GT(mesh.attributes().revision(weight.name), start);
    EXPECT_EQ(mesh.attributes().changedSince(weight.name, start).unwrap(),
              (std::vector<ChangedRange>{{1, 2}, {3, 5}, {7, 9}}));
    const u64 written = mesh.attributes().revision(weight.name);
    EXPECT_TRUE(mesh.attributes().changedSince(weight.name, written).unwrap().empty());

    mesh.attributes().writable(weight).unwrap().get()[0] = 3.0F;

    EXPECT_FALSE(mesh.attributes().changedSince(weight.name, written));
    EXPECT_TRUE(mesh.attributes().changedSince(weight.name, mesh.attributes().revision(weight.name)).unwrap().empty());
}

TEST(MeshAttributesTest, ChangedSinceGivesUpOnRevisionsOlderThanTheLog) {
    SurfaceMesh mesh = weightedGrid(8);
    const u64 start = mesh.attributes().revision(weight.name);
    u64 halfway = 0;
    for (u32 write = 0; write < 40; ++write) {
        // Every other point, so no two writes merge into one range.
        ASSERT_TRUE(mesh.attributes().set(weight, write * 2, 1.0F));
        if (write == 19) {
            halfway = mesh.attributes().revision(weight.name);
        }
    }

    EXPECT_FALSE(mesh.attributes().changedSince(weight.name, start));
    auto recent = mesh.attributes().changedSince(weight.name, halfway);
    ASSERT_TRUE(recent);
    ASSERT_EQ(recent.unwrap().size(), 20U);
    EXPECT_EQ(recent.unwrap().front(), (ChangedRange{40, 41}));
}

TEST(MeshAttributesTest, ChangedSinceKeepsEveryRevisionOfOneElementsRewrites) {
    SurfaceMesh mesh = weightedGrid(2);
    ASSERT_TRUE(mesh.attributes().set(weight, 1, 1.0F));
    const u64 first = mesh.attributes().revision(weight.name);
    ASSERT_TRUE(mesh.attributes().set(weight, 1, 2.0F));

    EXPECT_EQ(mesh.attributes().changedSince(weight.name, first).unwrap(), (std::vector<ChangedRange>{{1, 2}}));
    EXPECT_TRUE(mesh.attributes().changedSince(weight.name, mesh.attributes().revision(weight.name)).unwrap().empty());
}

TEST(MeshAttributesTest, ShrinkingADomainAdvancesTheRevisionOfItsColumns) {
    SurfaceMesh mesh = weightedGrid(2);
    const PointIndex isolated = mesh.addPoint();
    const u64 grown = mesh.attributes().revision(weight.name);

    ASSERT_TRUE(mesh.removePoint(isolated));

    EXPECT_EQ(mesh.pointCount(), 9U);
    EXPECT_GT(mesh.attributes().revision(weight.name), grown);
    EXPECT_TRUE(mesh.attributes().changedSince(weight.name, grown));
}

TEST(MeshAttributesTest, ChangedSinceGivesUpOnRevisionsOfADivergedCopy) {
    SurfaceMesh mesh = weightedGrid(2);
    SurfaceMesh copy = mesh;
    ASSERT_TRUE(copy.attributes().set(weight, 1, 1.0F));
    ASSERT_TRUE(mesh.attributes().set(weight, 2, 1.0F));

    EXPECT_FALSE(mesh.attributes().changedSince(weight.name, copy.attributes().revision(weight.name)));
}

TEST(MeshAttributesTest, UndoingAnEditIsAWriteOfWhatTheEditWrote) {
    SurfaceMesh mesh = weightedGrid(2);
    auto elements = mesh.record([](SurfaceMesh &edited) { return edited.attributes().set(weight, 1, 1.0F); });
    ASSERT_TRUE(elements) << elements.unwrap_err();
    const u64 element_edit = mesh.attributes().revision(weight.name);
    ASSERT_TRUE(elements.unwrap().undo(mesh));
    EXPECT_GT(mesh.attributes().revision(weight.name), element_edit);
    EXPECT_EQ(mesh.attributes().changedSince(weight.name, element_edit).unwrap(), (std::vector<ChangedRange>{{1, 2}}));

    auto column = mesh.record([](SurfaceMesh &edited) -> Result<Unit, std::string> {
        edited.attributes().writable(weight).unwrap().get()[0] = 1.0F;
        return Ok(unit);
    });
    ASSERT_TRUE(column) << column.unwrap_err();
    const u64 column_edit = mesh.attributes().revision(weight.name);
    ASSERT_TRUE(column.unwrap().undo(mesh));
    EXPECT_GT(mesh.attributes().revision(weight.name), column_edit);
    EXPECT_FALSE(mesh.attributes().changedSince(weight.name, column_edit));
}

TEST(MeshAttributesTest, SetRejectsRepeatedMissingAndOutOfRangeElements) {
    SurfaceMesh mesh = weightedGrid(1);

    EXPECT_FALSE(mesh.attributes().set(weight, {1, 1}, {1.0F, 2.0F}));
    EXPECT_FALSE(mesh.attributes().set(weight, {1}, {1.0F, 2.0F}));
    EXPECT_FALSE(mesh.attributes().set(weight, 4, 1.0F));
    EXPECT_FALSE(mesh.attributes().set(Attribute<f32>{"weight", AttributeDomain::Face}, 0, 1.0F));
    EXPECT_FALSE(mesh.attributes().set(Attribute<u32>{"weight", AttributeDomain::Point}, 0, 1U));
    EXPECT_FALSE(mesh.attributes().set(Attribute<f32>{"missing", AttributeDomain::Point}, 0, 1.0F));
    EXPECT_EQ(weights(mesh), std::vector<f32>(4, 0.0F));
}

TEST(MeshAttributesTest, UndoAndRedoRestoreEveryKindOfEdit) {
    SurfaceMesh mesh = weightedGrid(1);
    const SurfaceMesh before = mesh;

    auto recorded = mesh.record([](SurfaceMesh &edited) -> Result<Unit, std::string> {
        if (auto moved = edited.attributes().set(attributes::position, 0, Eigen::Vector3f(0, 0, 1)); !moved) {
            return moved;
        }
        if (auto added = edited.attributes().add(shade, 0.5F); !added) {
            return added;
        }
        if (auto removed = edited.attributes().remove(weight.name); !removed) {
            return removed;
        }
        edited.addPoint(Eigen::Vector3f(2, 2, 2));
        if (auto removed = edited.removeFace(FaceIndex(0)); !removed) {
            return Err(std::move(removed).unwrap_err());
        }
        return Ok(unit);
    });
    ASSERT_TRUE(recorded) << recorded.unwrap_err();
    MeshChange change = std::move(recorded).unwrap();
    const SurfaceMesh after = mesh;
    EXPECT_FALSE(change.empty());
    EXPECT_GT(change.bytes(), 0U);

    ASSERT_TRUE(change.undo(mesh));

    EXPECT_EQ(mesh.positions(), before.positions());
    EXPECT_EQ(mesh.cornerPoints(), before.cornerPoints());
    EXPECT_EQ(mesh.faceCount(), before.faceCount());
    EXPECT_EQ(weights(mesh), weights(before));
    EXPECT_FALSE(mesh.attributes().has(shade.name));
    EXPECT_FALSE(mesh.hasRadialEdgeAdjacency());
    auto valid = mesh.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();

    ASSERT_TRUE(change.redo(mesh));

    EXPECT_EQ(mesh.positions(), after.positions());
    EXPECT_EQ(mesh.cornerPoints(), after.cornerPoints());
    EXPECT_EQ(mesh.attributes().get(shade).unwrap().get(), after.attributes().get(shade).unwrap().get());
    EXPECT_FALSE(mesh.attributes().has(weight.name));
    EXPECT_TRUE(mesh.hasRadialEdgeAdjacency());
    valid = mesh.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();
}

TEST(MeshAttributesTest, AChangeAppliesOnlyToTheStateItWasRecordedAgainst) {
    SurfaceMesh mesh = weightedGrid(1);
    MeshChange change = recordWeight(mesh, 0, 1.0F).expect("existing point");

    EXPECT_FALSE(change.redo(mesh));
    ASSERT_TRUE(change.undo(mesh));
    EXPECT_FALSE(change.undo(mesh));
    ASSERT_TRUE(mesh.attributes().set(weight, 1, 2.0F));

    EXPECT_FALSE(change.redo(mesh));
    EXPECT_EQ(weights(mesh), (std::vector<f32>{0.0F, 2.0F, 0.0F, 0.0F}));
}

TEST(MeshAttributesTest, AFailedRecordingLeavesTheMeshAsItWas) {
    SurfaceMesh mesh = weightedGrid(1);
    MeshChange earlier = recordWeight(mesh, 0, 1.0F).expect("existing point");

    auto failed = mesh.record([](SurfaceMesh &edited) -> Result<Unit, std::string> {
        edited.attributes().set(weight, 1, 5.0F).expect("existing point");
        edited.removeFace(FaceIndex(0)).expect("existing face");
        return Err(std::string("gave up"));
    });

    ASSERT_FALSE(failed);
    EXPECT_EQ(weights(mesh), (std::vector<f32>{1.0F, 0.0F, 0.0F, 0.0F}));
    EXPECT_EQ(mesh.faceCount(), 2U);
    EXPECT_FALSE(mesh.hasRadialEdgeAdjacency());
    // The rollback restored the state too, so the earlier change still applies.
    EXPECT_TRUE(earlier.undo(mesh));
}

TEST(MeshAttributesTest, RecordingsDoNotNest) {
    SurfaceMesh mesh = weightedGrid(1);

    auto outer = mesh.record([](SurfaceMesh &edited) -> Result<Unit, std::string> {
        auto inner = recordWeight(edited, 0, 1.0F);
        if (inner) {
            return Err(std::string("a nested recording was accepted"));
        }
        return Ok(unit);
    });

    EXPECT_TRUE(outer) << outer.unwrap_err();
}

TEST(MeshAttributesTest, ProductionsMakeOutputsDerivedAndOutsideTheJournal) {
    SurfaceMesh mesh = weightedGrid(1);

    auto recorded = mesh.record([](SurfaceMesh &edited) -> Result<Unit, std::string> {
        produceShade(edited, 0.25F);
        return Ok(unit);
    });

    ASSERT_TRUE(recorded);
    EXPECT_TRUE(recorded.unwrap().empty());
    EXPECT_TRUE(mesh.attributes().isDerived(shade.name));
    EXPECT_TRUE(mesh.attributes().isFresh(shade.name));
    EXPECT_TRUE(recorded.unwrap().undo(mesh));
    EXPECT_TRUE(mesh.attributes().has(shade.name));

    ASSERT_TRUE(mesh.attributes().set(attributes::position, 0, Eigen::Vector3f(0, 0, 1)));
    EXPECT_FALSE(mesh.attributes().isFresh(shade.name));
    EXPECT_TRUE(mesh.attributes().isFresh(weight.name));
}

TEST(MeshAttributesTest, AnUncommittedProductionRemovesItsOutputs) {
    SurfaceMesh mesh = weightedGrid(1);
    {
        MeshAttributes::Production production = mesh.attributes().produce({shade.key()}, {});
        ASSERT_TRUE(mesh.attributes().writable(shade));
    }

    EXPECT_FALSE(mesh.attributes().has(shade.name));
}

TEST(MeshAttributesTest, AUserWriteJournalsADerivedColumnBeforePromotingIt) {
    SurfaceMesh mesh = weightedGrid(1);
    produceShade(mesh, 0.25F);

    auto recorded = mesh.record([](SurfaceMesh &edited) { return edited.attributes().set(shade, 0, 1.0F); });

    ASSERT_TRUE(recorded);
    EXPECT_FALSE(mesh.attributes().isDerived(shade.name));
    ASSERT_TRUE(recorded.unwrap().undo(mesh));
    EXPECT_TRUE(mesh.attributes().isDerived(shade.name));
    EXPECT_EQ(mesh.attributes().get(shade).unwrap().get()[0], 0.25F);
}

TEST(MeshAttributesTest, UndoingATopologyEditKeepsDerivedColumnsInStepButStale) {
    SurfaceMesh mesh = weightedGrid(1);
    produceShade(mesh, 0.25F);
    MeshChange change = mesh.record([](SurfaceMesh &edited) -> Result<Unit, std::string> {
                                if (auto removed = edited.removeFace(FaceIndex(0)); !removed) {
                                    return Err(std::move(removed).unwrap_err());
                                }
                                return Ok(unit);
                            })
                            .expect("existing face");
    EXPECT_EQ(mesh.attributes().get(shade).unwrap().get().size(), mesh.cornerCount());

    ASSERT_TRUE(change.undo(mesh));

    ASSERT_EQ(mesh.attributes().get(shade).unwrap().get().size(), mesh.cornerCount());
    EXPECT_TRUE(mesh.attributes().isDerived(shade.name));
    EXPECT_FALSE(mesh.attributes().isFresh(shade.name));
    auto valid = mesh.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();
}

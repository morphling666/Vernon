#include "render/frame/cull_tree.h"
#include "render/frame/frame_view.h"

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <map>
#include <random>
#include <set>
#include <string>
#include <vector>

namespace vernon::render {
namespace {

using Entries = std::map<u32, CullTree::Entry>;

/// The f64 signed distance, in meters, of the bounds' corner furthest along each plane, at the plane that cuts the
/// most.
f64 exactDistance(const CullVolume &volume, const geometry::AxisAlignedBound3d &bounds) {
    f64 worst = std::numeric_limits<f64>::infinity();
    for (const geometry::PlaneSurface3d &plane : volume.frustum.planes) {
        const f64 distance =
            plane.distance - plane.normal.dot(bounds.center()) + plane.normal.cwiseAbs().dot(bounds.halfExtent());
        worst = std::min(worst, distance / plane.normal.norm());
    }
    return worst;
}

geometry::AxisAlignedBound3d box(const Eigen::Vector3d &center, const Eigen::Vector3d &half_extent) {
    return geometry::AxisAlignedBound3d::fromCenter(center, half_extent);
}

/// The frustum of a view-projection that maps positions relative to `origin`.
CullVolume viewVolume(const Eigen::Matrix4f &view_projection, const Eigen::Vector3d &origin, u8 classes) {
    return {geometry::Frustum3d::fromViewProjection(view_projection.cast<f64>()).translated(origin), classes};
}

/// Checks that every list of `visible` reports each entry the exact test puts more than `tolerance` inside its volume,
/// none it puts more than `tolerance` outside, and none twice.
void expectLists(const Entries &entries, const std::vector<CullVolume> &volumes, const CullLists &visible,
                 f64 tolerance, const std::string &label) {
    for (usize volume = 0; volume < volumes.size(); ++volume) {
        const std::set<u32> reported(visible[volume].begin(), visible[volume].end());
        EXPECT_EQ(reported.size(), visible[volume].size()) << label << ": volume " << volume << " repeats an entry";
        for (const auto &[id, entry] : entries) {
            if ((entry.classes & volumes[volume].classes) == 0) {
                EXPECT_EQ(reported.count(id), 0U)
                    << label << ": volume " << volume << " reports entry " << id << " of other classes";
                continue;
            }
            const f64 distance = exactDistance(volumes[volume], entry.bounds);
            if (distance > tolerance) {
                EXPECT_EQ(reported.count(id), 1U)
                    << label << ": volume " << volume << " misses entry " << id << " at " << distance;
            } else if (distance < -tolerance) {
                EXPECT_EQ(reported.count(id), 0U)
                    << label << ": volume " << volume << " reports entry " << id << " at " << distance;
            }
        }
        for (const u32 id : reported) {
            EXPECT_EQ(entries.count(id), 1U) << label << ": volume " << volume << " reports absent entry " << id;
        }
    }
}

void expectCulls(const CullTree &tree, const Entries &entries, const std::vector<CullVolume> &volumes, f64 tolerance) {
    CullLists visible;
    auto culled = tree.cull(volumes, visible);
    ASSERT_TRUE(culled) << culled.unwrap_err();
    expectLists(entries, volumes, visible, tolerance, "cull");
    CullLists flat;
    auto flat_culled = tree.cullFlat(volumes, flat);
    ASSERT_TRUE(flat_culled) << flat_culled.unwrap_err();
    expectLists(entries, volumes, flat, tolerance, "cullFlat");
}

class CullTreeTest : public ::testing::Test {
protected:
    f64 uniform(f64 low, f64 high) { return std::uniform_real_distribution<f64>(low, high)(random_); }

    Eigen::Vector3d point(const Eigen::Vector3d &center, f64 half_size) {
        return center + Eigen::Vector3d(uniform(-half_size, half_size), uniform(-half_size, half_size),
                                        uniform(-half_size, half_size));
    }

    /// Mostly small boxes with a few large ones, so leaves and branches overlap the way scene bounds do.
    geometry::AxisAlignedBound3d bounds(const Eigen::Vector3d &center, f64 half_size) {
        const f64 size = uniform(0.0, 1.0) < 0.05 ? uniform(5.0, 40.0) : uniform(0.05, 3.0);
        const Eigen::Vector3d at = point(center, half_size);
        return box(at, Eigen::Vector3d(size * uniform(0.2, 1.0), size * uniform(0.2, 1.0), size * uniform(0.2, 1.0)));
    }

    u8 classes() { return static_cast<u8>(1U + (random_() % 3U)); }

    /// A perspective frustum at a random place and orientation around `center`.
    CullVolume frustum(const Eigen::Vector3d &center, f64 half_size, u8 volume_classes) {
        const Eigen::Vector3f axis =
            Eigen::Vector3f(static_cast<f32>(uniform(-1.0, 1.0)), static_cast<f32>(uniform(-1.0, 1.0)),
                            static_cast<f32>(uniform(-1.0, 1.0)))
                .normalized();
        const Eigen::Matrix3f rotation =
            Eigen::AngleAxisf(static_cast<f32>(uniform(0.0, 2.0 * EIGEN_PI)), axis).toRotationMatrix();
        Eigen::Matrix4f view = Eigen::Matrix4f::Identity();
        view.topLeftCorner<3, 3>() = rotation.transpose();
        const Eigen::Matrix4f projection =
            perspective(static_cast<f32>(uniform(0.5, 1.6)), static_cast<f32>(uniform(0.5, 2.0)), 0.1F,
                        static_cast<f32>(uniform(20.0, 300.0)));
        return viewVolume(projection * view, point(center, half_size), volume_classes);
    }

    std::mt19937 random_{7};
};

TEST_F(CullTreeTest, CullsReportTheEntriesEachVolumeTouches) {
    const Eigen::Vector3d center = Eigen::Vector3d::Zero();
    std::vector<CullTree::Entry> built;
    Entries entries;
    for (u32 id = 0; id < 5000; ++id) {
        const CullTree::Entry entry{id * 3, bounds(center, 200.0), classes()};
        built.push_back(entry);
        entries[entry.id] = entry;
    }
    CullTree tree;
    tree.build(built);
    auto valid = tree.validate();
    ASSERT_TRUE(valid) << valid.unwrap_err();
    for (u32 round = 0; round < 8; ++round) {
        std::vector<CullVolume> volumes;
        for (usize volume = 0; volume < max_cull_volumes; ++volume) {
            volumes.push_back(frustum(center, 200.0, classes()));
        }
        expectCulls(tree, entries, volumes, 1.0e-4);
    }
}

TEST_F(CullTreeTest, RandomEditsKeepTheTreeValidAndItsCullsExact) {
    const Eigen::Vector3d center = Eigen::Vector3d::Zero();
    CullTree tree;
    Entries entries;
    for (u32 step = 0; step < 6000; ++step) {
        const u32 id = random_() % 1500U;
        const u32 choice = random_() % 10U;
        std::string operation;
        if (entries.count(id) == 0) {
            const CullTree::Entry entry{id, bounds(center, 150.0), classes()};
            tree.insert(entry);
            entries[id] = entry;
            operation = "insert";
        } else if (choice < 3) {
            tree.remove(id);
            entries.erase(id);
            operation = "remove";
        } else if (choice < 7) {
            geometry::AxisAlignedBound3d moved = entries[id].bounds;
            moved = box(point(moved.center(), 2.0), moved.halfExtent());
            tree.move(id, moved);
            entries[id].bounds = moved;
            operation = "nudge";
        } else if (choice < 9) {
            const geometry::AxisAlignedBound3d moved = bounds(center, 150.0);
            tree.move(id, moved);
            entries[id].bounds = moved;
            operation = "teleport";
        } else {
            const u8 reclassified = classes();
            tree.setClasses(id, reclassified);
            entries[id].classes = reclassified;
            operation = "setClasses";
        }
        auto valid = tree.validate();
        ASSERT_TRUE(valid) << "after " << operation << " of " << id << " at step " << step << ": "
                           << valid.unwrap_err();
        ASSERT_EQ(tree.size(), entries.size());
        if (step % 500 == 499) {
            expectCulls(tree, entries, {frustum(center, 150.0, 1), frustum(center, 150.0, 6)}, 1.0e-4);
        }
    }
    for (const auto &[id, entry] : entries) {
        tree.remove(id);
        auto valid = tree.validate();
        ASSERT_TRUE(valid) << "after draining " << id << ": " << valid.unwrap_err();
    }
    EXPECT_EQ(tree.size(), 0U);
}

TEST_F(CullTreeTest, BuildsOfEverySizeAreValid) {
    for (const u32 count : {1U, 2U, 63U, 64U, 65U, 129U, 1000U, 4097U, 40000U}) {
        std::vector<CullTree::Entry> built;
        for (u32 id = 0; id < count; ++id) {
            built.push_back({id, bounds(Eigen::Vector3d::Zero(), 500.0), classes()});
        }
        CullTree tree;
        tree.build(built);
        auto valid = tree.validate();
        ASSERT_TRUE(valid) << "build of " << count << ": " << valid.unwrap_err();
        ASSERT_EQ(tree.size(), count);
        tree.insert({count, bounds(Eigen::Vector3d::Zero(), 500.0), 1});
        tree.remove(0);
        valid = tree.validate();
        ASSERT_TRUE(valid) << "edit after build of " << count << ": " << valid.unwrap_err();
    }
}

TEST_F(CullTreeTest, NodesInsideAVolumeAreReportedWithoutTestingTheirEntries) {
    std::vector<CullTree::Entry> built;
    Entries entries;
    for (u32 id = 0; id < 4096; ++id) {
        const CullTree::Entry entry{id,
                                    box(point(Eigen::Vector3d(0.0, 0.0, -100.0), 20.0), Eigen::Vector3d::Constant(0.1)),
                                    static_cast<u8>(1U + (id % 2U))};
        built.push_back(entry);
        entries[id] = entry;
    }
    CullTree tree;
    tree.build(built);
    const CullVolume all = viewVolume(perspective(1.5F, 1.0F, 0.1F, 1000.0F), Eigen::Vector3d::Zero(), 3);
    const CullVolume odd = viewVolume(perspective(1.5F, 1.0F, 0.1F, 1000.0F), Eigen::Vector3d::Zero(), 2);
    CullLists visible;
    auto culled = tree.cull({all, odd}, visible);
    ASSERT_TRUE(culled) << culled.unwrap_err();
    EXPECT_EQ(culled.unwrap().leaf_lanes_tested, 0U);
    EXPECT_EQ(culled.unwrap().entries_accepted, 4096U + 2048U);
    EXPECT_EQ(visible[0].size(), 4096U);
    EXPECT_EQ(visible[1].size(), 2048U);
    expectLists(entries, {all, odd}, visible, 1.0e-4, "cull");

    // Half the entries lie left of the camera's view: only leaves cut by its left plane test their entries.
    Eigen::Matrix4f view = Eigen::Matrix4f::Identity();
    view.topLeftCorner<3, 3>() = Eigen::AngleAxisf(0.75F, Eigen::Vector3f::UnitY()).toRotationMatrix().transpose();
    const CullVolume half = viewVolume(perspective(1.5F, 1.0F, 0.1F, 1000.0F) * view, Eigen::Vector3d::Zero(), 3);
    CullLists half_visible;
    culled = tree.cull({half}, half_visible);
    ASSERT_TRUE(culled) << culled.unwrap_err();
    EXPECT_GT(culled.unwrap().entries_accepted, 0U);
    EXPECT_LT(culled.unwrap().leaf_lanes_tested, 4096U);
    expectLists(entries, {half}, half_visible, 1.0e-4, "half cull");
}

TEST_F(CullTreeTest, PlanetScaleBoundsCullAtCentimeterBoxes) {
    const Eigen::Vector3d surface(6371000.0, 1234567.0, -2345678.0);
    std::vector<CullTree::Entry> built;
    Entries entries;
    for (u32 id = 0; id < 3000; ++id) {
        const CullTree::Entry entry{id, box(point(surface, 60.0), Eigen::Vector3d::Constant(0.01)), 1};
        built.push_back(entry);
        entries[id] = entry;
    }
    CullTree tree;
    tree.build(built);
    for (u32 id = 3000; id < 3500; ++id) {
        const CullTree::Entry entry{id, box(point(surface, 60.0), Eigen::Vector3d::Constant(0.01)), 1};
        tree.insert(entry);
        entries[id] = entry;
    }
    auto valid = tree.validate();
    ASSERT_TRUE(valid) << valid.unwrap_err();
    for (u32 round = 0; round < 16; ++round) {
        expectCulls(tree, entries, {frustum(surface, 60.0, 1)}, 1.0e-4);
    }
}

TEST_F(CullTreeTest, CullsRejectMoreVolumesThanTheyTrack) {
    CullTree tree;
    tree.insert({0, box(Eigen::Vector3d::Zero(), Eigen::Vector3d::Ones()), 1});
    const std::vector<CullVolume> volumes(max_cull_volumes + 1,
                                          viewVolume(perspective(1.0F, 1.0F, 0.1F, 10.0F), Eigen::Vector3d::Zero(), 1));
    CullLists visible;
    EXPECT_FALSE(tree.cull(volumes, visible));
    EXPECT_FALSE(tree.cullFlat(volumes, visible));
}

} // namespace
} // namespace vernon::render

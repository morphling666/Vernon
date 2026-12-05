#include "geometry/common/polyline.hpp"
#include "geometry/volume_mesh/tet_mesh.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <numeric>

using namespace vernon;
using namespace vernon::geometry;

namespace {

/// An n^3 grid of unit cells, each split into the 6 tets of its Kuhn subdivision (the paths from its low corner to
/// its high one), which conform across cells since every cell's diagonal runs the same way.
TetMesh kuhnGrid(u32 n) {
    std::vector<Eigen::Vector3d> positions;
    const auto id = [&](u32 x, u32 y, u32 z) { return x + ((n + 1) * (y + ((n + 1) * z))); };
    for (u32 z = 0; z <= n; ++z) {
        for (u32 y = 0; y <= n; ++y) {
            for (u32 x = 0; x <= n; ++x) {
                positions.emplace_back(x, y, z);
            }
        }
    }
    std::vector<std::array<u32, 4>> tets;
    std::array<u32, 3> axes = {0, 1, 2};
    for (u32 z = 0; z < n; ++z) {
        for (u32 y = 0; y < n; ++y) {
            for (u32 x = 0; x < n; ++x) {
                std::sort(axes.begin(), axes.end());
                do {
                    std::array<u32, 3> at = {x, y, z};
                    std::array<u32, 4> tet{};
                    tet[0] = id(at[0], at[1], at[2]);
                    for (usize k = 0; k < 3; ++k) {
                        ++at[axes[k]];
                        tet[k + 1] = id(at[0], at[1], at[2]);
                    }
                    const Eigen::Vector3d &a = positions[tet[0]];
                    if ((positions[tet[1]] - a).dot((positions[tet[2]] - a).cross(positions[tet[3]] - a)) < 0.0) {
                        std::swap(tet[2], tet[3]);
                    }
                    tets.push_back(tet);
                } while (std::next_permutation(axes.begin(), axes.end()));
            }
        }
    }
    return TetMesh::create(std::move(positions), std::move(tets)).unwrap();
}

} // namespace

TEST(TetMeshTest, AKuhnGridIsValidWithItsSurfaceAsItsBoundary) {
    const TetMesh mesh = kuhnGrid(2);
    const auto valid = mesh.validate();
    ASSERT_TRUE(valid) << valid.unwrap_err();
    EXPECT_EQ(mesh.tetCount(), 48U);
    EXPECT_EQ(mesh.boundaryFaces().size(), 6U * 4U * 2U);
    EXPECT_EQ(mesh.boundaryPoints().size(), 27U - 1U) << "every point but the center";
    f64 volume = 0.0;
    for (u32 t = 0; t < mesh.tetCount(); ++t) {
        volume += mesh.volume(t);
    }
    EXPECT_NEAR(volume, 8.0, 1e-12);
    const Eigen::Vector3d center = Eigen::Vector3d::Constant(1.0);
    for (const std::array<u32, 3> &face : mesh.boundaryFaces()) {
        const Eigen::Vector3d &a = mesh.positions()[face[0]];
        const Eigen::Vector3d normal = (mesh.positions()[face[1]] - a).cross(mesh.positions()[face[2]] - a);
        EXPECT_GT(normal.dot(a - center), 0.0) << "boundary faces wind outward";
    }
}

TEST(TetMeshTest, LocatingAPointGivesWeightsThatReproduceIt) {
    const TetMesh mesh = kuhnGrid(2);
    for (const Eigen::Vector3d &point :
         {Eigen::Vector3d(0.3, 1.7, 0.2), Eigen::Vector3d(1.0, 1.0, 1.0), Eigen::Vector3d(2.0, 0.0, 0.5)}) {
        const auto found = mesh.locate(point);
        ASSERT_TRUE(found);
        EXPECT_GE(found->weights.minCoeff(), -1e-9);
        EXPECT_NEAR(found->weights.sum(), 1.0, 1e-12);
        Eigen::Vector3d rebuilt = Eigen::Vector3d::Zero();
        for (usize k = 0; k < 4; ++k) {
            rebuilt += found->weights[static_cast<Eigen::Index>(k)] * mesh.positions()[mesh.tets()[found->tet][k]];
        }
        EXPECT_LT((rebuilt - point).norm(), 1e-12);
    }
    EXPECT_FALSE(mesh.locate(Eigen::Vector3d(2.5, 1.0, 1.0)));
    const TetLocation outside = mesh.nearest(Eigen::Vector3d(2.5, 1.0, 1.0));
    EXPECT_LT(outside.weights.minCoeff(), 0.0) << "an outside point extrapolates from the tet nearest it";
    const std::array<u32, 4> &tet = mesh.tets()[outside.tet];
    EXPECT_TRUE(std::any_of(tet.begin(), tet.end(), [&](u32 p) { return mesh.positions()[p].x() == 2.0; }));
}

TEST(TetMeshTest, CreateRefusesInvertedTetsAndFacesOfThreeTets) {
    std::vector<Eigen::Vector3d> points = {
        {0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0, 0, -1}, {0.2, 0.2, 0.5},
    };
    EXPECT_TRUE(TetMesh::create(points, {{0, 1, 2, 3}}));
    EXPECT_TRUE(TetMesh::create(points, {{0, 2, 1, 3}}).is_err());
    EXPECT_TRUE(TetMesh::create(points, {{0, 1, 2, 7}}).is_err());
    EXPECT_TRUE(TetMesh::create(points, {{0, 1, 1, 3}}).is_err());
    EXPECT_TRUE(TetMesh::create(points, {{0, 1, 2, 3}, {0, 2, 1, 4}, {0, 1, 2, 5}}).is_err());
}

TEST(PolylineTest, NearestFindsTheSegmentAndItsParameter) {
    auto line = Polyline::create({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {0, 5, 0}, {0, 6, 0}}, {0, 3, 5});
    ASSERT_TRUE(line);
    EXPECT_EQ(line.unwrap().strandCount(), 2U);
    const PolylineLocation at = line.unwrap().nearest(Eigen::Vector3d(1.25, 0.3, 0.0));
    EXPECT_EQ(at.segment, 1U);
    EXPECT_NEAR(at.along, 0.25, 1e-12);
    EXPECT_EQ(line.unwrap().nearest(Eigen::Vector3d(0.0, 7.0, 0.0)).segment, 3U);
    EXPECT_TRUE(Polyline::create({{0, 0, 0}, {1, 0, 0}}, {0, 1, 2}).is_err());
    EXPECT_TRUE(Polyline::create({{0, 0, 0}, {0, 0, 0}}, {0, 2}).is_err());
}

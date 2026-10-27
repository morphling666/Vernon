#include "geometry/algorithm/bijective_parameterization.h"
#include "geometry/algorithm/unwrap_uvs.h"
#include "geometry/common/bound.hpp"
#include "mesh_fixtures.h"
#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <map>

using namespace vernon;
using namespace vernon::geometry;

namespace {

/// The faces' triangles over the points they use.
ParameterizationChart chartOf(const SurfaceMesh &mesh) {
    ParameterizationChart chart;
    std::map<u32, u32> local;
    auto point = [&](CornerIndex corner) {
        const PointIndex index = mesh.cornerPoint(corner);
        auto [entry, added] = local.emplace(index.value, static_cast<u32>(chart.positions.size()));
        if (added) {
            chart.positions.push_back(mesh.positions()[index.value].cast<f64>());
        }
        return entry->second;
    };
    for (FaceIndex face : mesh.faces()) {
        for (const std::array<CornerIndex, 3> &triangle : mesh.faceTriangles(face)) {
            chart.triangles.push_back({point(triangle[0]), point(triangle[1]), point(triangle[2])});
        }
    }
    return chart;
}

Result<Unit, std::string> unwrap(SurfaceMesh &mesh) {
    mesh.buildRadialEdgeAdjacency();
    return UnwrapUVs().run(mesh);
}

f64 signedArea(const Eigen::Vector2d &a, const Eigen::Vector2d &b, const Eigen::Vector2d &c) {
    const Eigen::Vector2d ab = b - a;
    const Eigen::Vector2d ac = c - a;
    return 0.5 * ((ab.x() * ac.y()) - (ab.y() * ac.x()));
}

bool segmentsCross(const Eigen::Vector2d &a, const Eigen::Vector2d &b, const Eigen::Vector2d &c,
                   const Eigen::Vector2d &d) {
    return signedArea(a, b, c) * signedArea(a, b, d) < 0.0 && signedArea(c, d, a) * signedArea(c, d, b) < 0.0;
}

/// Every triangle keeps a positive uv area and no two boundary edges that share no vertex cross: together the
/// layout is overlap free.
void expectBijective(const ParameterizationChart &chart, const std::vector<Eigen::Vector2d> &uvs) {
    std::map<std::pair<u32, u32>, usize> half_edges;
    for (const auto &triangle : chart.triangles) {
        EXPECT_GT(signedArea(uvs[triangle[0]], uvs[triangle[1]], uvs[triangle[2]]), 0.0);
        for (usize c = 0; c < 3; ++c) {
            ++half_edges[{triangle[c], triangle[(c + 1) % 3]}];
        }
    }
    std::vector<std::pair<u32, u32>> boundary;
    for (const auto &[edge, count] : half_edges) {
        if (half_edges.count({edge.second, edge.first}) == 0) {
            boundary.push_back(edge);
        }
    }
    for (usize i = 0; i < boundary.size(); ++i) {
        for (usize j = i + 1; j < boundary.size(); ++j) {
            const auto [a, b] = boundary[i];
            const auto [c, d] = boundary[j];
            if (a == c || a == d || b == c || b == d) {
                continue;
            }
            EXPECT_FALSE(segmentsCross(uvs[a], uvs[b], uvs[c], uvs[d])) << a << "-" << b << " x " << c << "-" << d;
        }
    }
}

/// `bound` sits just above the converged distortion, which full Newton steps reach within about 20 iterations.
void expectLowerDistortionThanTutte(const std::string &model, f64 bound) {
    const ParameterizationChart chart = chartOf(fixtures::loadTestObj(model));

    auto tutte = parameterizeBijective(chart, {0});
    auto optimized = parameterizeBijective(chart);

    ASSERT_TRUE(tutte) << tutte.unwrap_err();
    ASSERT_TRUE(optimized) << optimized.unwrap_err();
    expectBijective(chart, optimized.unwrap());
    const f64 before = symmetricDirichletDistortion(chart, tutte.unwrap());
    const f64 after = symmetricDirichletDistortion(chart, optimized.unwrap());
    EXPECT_LT(after, before);
    EXPECT_LT(after, bound) << "Tutte: " << before;
}

} // namespace

TEST(BijectiveParameterizationTest, FlatGridBecomesAnIsometry) {
    const ParameterizationChart chart = chartOf(fixtures::grid(6));

    auto uvs = parameterizeBijective(chart);

    ASSERT_TRUE(uvs) << uvs.unwrap_err();
    expectBijective(chart, uvs.unwrap());
    EXPECT_NEAR(symmetricDirichletDistortion(chart, uvs.unwrap()), 4.0, 1e-3);
}

TEST(BijectiveParameterizationTest, ChartWithAHoleStaysBijective) {
    const ParameterizationChart chart = chartOf(fixtures::grid(6, 1.0F, {14, 15, 20, 21}));

    auto uvs = parameterizeBijective(chart);

    ASSERT_TRUE(uvs) << uvs.unwrap_err();
    expectBijective(chart, uvs.unwrap());
    EXPECT_NEAR(symmetricDirichletDistortion(chart, uvs.unwrap()), 4.0, 1e-2);
}

TEST(BijectiveParameterizationTest, NefertitiFaceBeatsTutte) {
    expectLowerDistortionThanTutte("nefertiti_face/Nefertiti_face.obj", 4.05);
}

TEST(BijectiveParameterizationTest, CatHeadBeatsTutte) {
    expectLowerDistortionThanTutte("cat_head/Cat_head.obj", 5.65);
}

TEST(BijectiveParameterizationTest, BunnyHeadBeatsTutte) {
    expectLowerDistortionThanTutte("bunny_head/Bunny_head.obj", 9.1);
}

TEST(BijectiveParameterizationTest, RejectsClosedCharts) {
    auto uvs = parameterizeBijective(chartOf(fixtures::cube()));

    ASSERT_FALSE(uvs);
    EXPECT_NE(uvs.unwrap_err().find("closed"), std::string::npos) << uvs.unwrap_err();
}

TEST(BijectiveParameterizationTest, RejectsInconsistentOrientation) {
    ParameterizationChart chart = chartOf(fixtures::grid(2));
    std::swap(chart.triangles[0][1], chart.triangles[0][2]);

    auto uvs = parameterizeBijective(chart);

    ASSERT_FALSE(uvs);
    EXPECT_NE(uvs.unwrap_err().find("same direction"), std::string::npos) << uvs.unwrap_err();
}

TEST(UnwrapUVsTest, PacksSeparateChartsWithoutOverlapInsideTheUnitSquare) {
    SurfaceMesh mesh = fixtures::grid(3);
    const usize first_chart_points = mesh.pointCount();
    for (usize i = 0; i < first_chart_points; ++i) {
        mesh.addPoint(mesh.positions()[i] * 2.0F + Eigen::Vector3f(0, 0, 1));
    }
    for (FaceIndex face : mesh.faces()) {
        std::vector<PointIndex> copied;
        for (PointIndex point : mesh.facePoints(face)) {
            copied.emplace_back(static_cast<u32>(point.value + first_chart_points));
        }
        mesh.addFace(copied).expect("copied face");
    }

    ASSERT_TRUE(unwrap(mesh));

    const auto &uv0 = mesh.attributes().get(attributes::uv0).unwrap().get();
    std::array<geometry::AxisAlignedBound2f, 2> boxes;
    std::array<f64, 2> areas{0.0, 0.0};
    for (FaceIndex face : mesh.faces()) {
        const usize chart = mesh.cornerPoint(mesh.faceFirst(face)).value >= first_chart_points ? 1 : 0;
        const std::vector<CornerIndex> corners = mesh.faceCorners(face).collect();
        const f64 area = signedArea(uv0[corners[0].value].cast<f64>(), uv0[corners[1].value].cast<f64>(),
                                    uv0[corners[2].value].cast<f64>());
        EXPECT_GT(area, 0.0);
        areas[chart] += area;
        for (CornerIndex corner : corners) {
            EXPECT_GE(uv0[corner.value].minCoeff(), 0.0F);
            EXPECT_LE(uv0[corner.value].maxCoeff(), 1.0F + 1e-6F);
            boxes[chart].Union(Eigen::Vector2f(uv0[corner.value]));
        }
    }
    EXPECT_FALSE(boxes[0].boundIntersection(boxes[1]));
    EXPECT_NEAR(areas[1] / areas[0], 4.0, 1e-2);
}

TEST(UnwrapUVsTest, CornersOfAPointShareItsUv) {
    SurfaceMesh mesh = fixtures::loadTestObj("nefertiti_face/Nefertiti_face.obj");

    ASSERT_TRUE(unwrap(mesh));

    const auto &uv0 = mesh.attributes().get(attributes::uv0).unwrap().get();
    std::map<u32, Eigen::Vector2f> point_uv;
    for (CornerIndex corner : mesh.corners()) {
        auto [entry, added] = point_uv.emplace(mesh.cornerPoint(corner).value, uv0[corner.value]);
        EXPECT_TRUE(added || entry->second == uv0[corner.value]) << "point " << entry->first;
    }
}

TEST(UnwrapUVsTest, RejectsNonManifoldEdges) {
    SurfaceMesh mesh = fixtures::grid(1);
    const PointIndex apex = mesh.addPoint(Eigen::Vector3f(0.5F, 0.5F, 1.0F));
    mesh.addFace({PointIndex(0), PointIndex(3), apex}).expect("third face on the diagonal");

    auto run = UnwrapUVs().run(mesh);

    ASSERT_FALSE(run);
    EXPECT_NE(run.unwrap_err().find("has 3 faces"), std::string::npos) << run.unwrap_err();
}

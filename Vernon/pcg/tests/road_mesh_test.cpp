#include "pcg/mesh/road_mesh.h"

#include "geometry/surface_mesh/mesh_attributes.h"

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>

namespace vernon {
namespace pcg {
namespace pcg {
namespace {

namespace attributes = geometry::attributes;
using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;

constexpr f64 radius = 6371000.0;
const Vec3 anchor = Vec3(1.0, 1.0, 1.0).normalized();

/// A payload laid out as engine/location/placement/roads.py's RoadPayload serializes.
std::string encode(const RoadShape &shape, i32 version = road_payload_version) {
    std::string out;
    const auto put = [&out](const auto &value) { out.append(reinterpret_cast<const char *>(&value), sizeof(value)); };
    put(version);
    put(shape.anchor.x());
    put(shape.anchor.y());
    put(shape.anchor.z());
    put(static_cast<i32>(shape.vertices.size() * 3));
    for (const Vec3 &v : shape.vertices) {
        put(static_cast<f32>(v.x()));
        put(static_cast<f32>(v.y()));
        put(static_cast<f32>(v.z()));
    }
    put(static_cast<i32>(shape.triangles.size() * 3));
    for (const RoadTriangle &t : shape.triangles) {
        for (const u32 corner : t.corners) {
            put(static_cast<i32>(corner));
        }
    }
    put(static_cast<i32>(shape.triangles.size()));
    for (const RoadTriangle &t : shape.triangles) {
        put(static_cast<u8>(static_cast<u8>(t.surface) | (t.deck ? road_deck_flag : 0U)));
    }
    usize points = 0;
    for (const RoadLine &line : shape.lines) {
        points += line.points.size();
    }
    put(static_cast<i32>(points * 3));
    for (const RoadLine &line : shape.lines) {
        for (const Vec3 &p : line.points) {
            put(static_cast<f32>(p.x()));
            put(static_cast<f32>(p.y()));
            put(static_cast<f32>(p.z()));
        }
    }
    put(static_cast<i32>(shape.lines.size()));
    for (const RoadLine &line : shape.lines) {
        put(static_cast<i32>(line.points.size()));
    }
    put(static_cast<i32>(shape.lines.size()));
    for (const RoadLine &line : shape.lines) {
        put(static_cast<u8>(static_cast<u8>(line.kind) | (line.raised ? road_raised_flag : 0U)));
    }
    put(static_cast<i32>(shape.lines.size()));
    for (const RoadLine &line : shape.lines) {
        put(static_cast<f32>(line.along));
    }
    return out;
}

/// A square of `surface` from `lo` to `hi` at grade `z`, as two counterclockwise triangles.
RoadShape square(const Vec2 &lo, const Vec2 &hi, f64 z, RoadSurface surface, bool deck = false,
                 const Vec3 &at = anchor) {
    RoadShape shape;
    shape.anchor = at;
    shape.vertices = {{lo.x(), lo.y(), z}, {hi.x(), lo.y(), z}, {hi.x(), hi.y(), z}, {lo.x(), hi.y(), z}};
    shape.triangles = {{{0, 1, 2}, surface, deck}, {{0, 2, 3}, surface, deck}};
    return shape;
}

RoadLine line(RoadLineKind kind, std::vector<Vec3> points, bool raised = false, f64 along = 0.0) {
    return RoadLine{kind, raised, along, std::move(points)};
}

/// A sphere of `radius`, as a planet's surface keys its points.
const Planet &sphere() {
    static const Planet planet(radius, 2, 1, std::filesystem::temp_directory_path() / "vernon_road_mesh_test");
    return planet;
}
const SphereSurface &sphereSurface() {
    static const SphereSurface surface(sphere());
    return surface;
}

RoadGround flat(f64 height = 0.0) {
    return RoadGround{&sphereSurface(), [height](const Vec3 &) { return height; }, anchor * radius};
}

/// The anchor's tangent plane, as road_mesh.cpp and roads.py lay it.
struct Plane {
    Vec3 up;
    Vec3 east;
    Vec3 north;
    explicit Plane(const Vec3 &a) : up(a.normalized()) {
        east = Vec3::UnitZ().cross(up).normalized();
        north = up.cross(east);
    }
    Vec2 project(const Vec3 &direction) const {
        const Vec3 q = (direction / direction.dot(up)) - up;
        return {radius * q.dot(east), radius * q.dot(north)};
    }
};

/// Per face, its slot, its normal and its points in planet coordinates.
struct Face {
    u32 slot;
    Vec3 normal;
    std::vector<Vec3> points;
};

std::vector<Face> faces(const geometry::SurfaceMesh &mesh, const Vec3 &origin) {
    const auto &slots = mesh.attributes().get(attributes::material_slot).expect("roads have slots").get();
    const auto &normals = mesh.attributes().get(attributes::normal).expect("roads have normals").get();
    std::vector<Face> out;
    for (const geometry::FaceIndex f : mesh.faces()) {
        Face face{slots[f.value], Vec3::Zero(), {}};
        for (const geometry::CornerIndex corner : mesh.faceCorners(f)) {
            face.points.push_back(mesh.positions()[mesh.cornerPoint(corner).value].cast<f64>() + origin);
            face.normal = normals[corner.value].cast<f64>();
        }
        out.push_back(std::move(face));
    }
    return out;
}

f64 heightOf(const Vec3 &p) { return p.norm() - radius; }

struct Grown {
    std::vector<Face> faces;
    std::vector<RoadRailing> railings;
    std::vector<RoadDeckTriangle> decks;
};

Grown grow(const std::vector<RoadShape> &roads, RoadGround ground) {
    const Vec3 origin = ground.origin;
    RoadMeshBuilder builder(std::move(ground));
    for (const RoadShape &road : roads) {
        auto added = builder.add(road);
        EXPECT_TRUE(added) << added.unwrap_err();
    }
    Grown grown{{}, builder.railings(), builder.decks()};
    auto mesh = std::move(builder).finish();
    EXPECT_TRUE(mesh) << mesh.unwrap_err();
    grown.faces = faces(mesh.unwrap(), origin);
    return grown;
}

/// Whether a face looks up, along the sphere's normal under it.
bool facesUp(const Face &face) { return face.normal.dot(face.points.front().normalized()) > 0.9; }
bool facesDown(const Face &face) { return face.normal.dot(face.points.front().normalized()) < -0.9; }

TEST(RoadMeshTest, DecodesThePayloadTheServerWrites) {
    RoadShape shape = square({0.0, 0.0}, {4.0, 2.0}, 1.5, RoadSurface::Major, true);
    shape.triangles[1].surface = RoadSurface::Sidewalk;
    shape.lines.push_back(line(RoadLineKind::DeckEdge, {{0.0, 0.0, 1.5}, {4.0, 0.0, 1.5}}, true));
    shape.lines.push_back(line(RoadLineKind::Dashed, {{0.0, 1.0, 1.5}, {2.0, 1.0, 1.5}, {4.0, 1.0, 1.5}}, false, 7.5));
    auto decoded = decodeRoad(encode(shape));
    ASSERT_TRUE(decoded) << decoded.unwrap_err();
    const RoadShape &road = decoded.unwrap();
    EXPECT_TRUE(road.anchor.isApprox(anchor, 1e-12));
    ASSERT_EQ(road.vertices.size(), 4U);
    EXPECT_TRUE(road.vertices[2].isApprox(Vec3(4.0, 2.0, 1.5), 1e-6));
    ASSERT_EQ(road.triangles.size(), 2U);
    EXPECT_EQ(road.triangles[0].surface, RoadSurface::Major);
    EXPECT_EQ(road.triangles[1].surface, RoadSurface::Sidewalk);
    EXPECT_TRUE(road.triangles[0].deck && road.triangles[1].deck);
    EXPECT_EQ(road.triangles[1].corners, (std::array<u32, 3>{0, 2, 3}));
    ASSERT_EQ(road.lines.size(), 2U);
    EXPECT_EQ(road.lines[0].kind, RoadLineKind::DeckEdge);
    EXPECT_TRUE(road.lines[0].raised);
    EXPECT_EQ(road.lines[1].kind, RoadLineKind::Dashed);
    EXPECT_FALSE(road.lines[1].raised);
    EXPECT_EQ(road.lines[1].points.size(), 3U);
    EXPECT_DOUBLE_EQ(road.lines[1].along, 7.5);
}

TEST(RoadMeshTest, RejectsMalformedPayloads) {
    const RoadShape good = square({0.0, 0.0}, {1.0, 1.0}, 0.0, RoadSurface::Minor);
    ASSERT_TRUE(decodeRoad(encode(good)));
    EXPECT_FALSE(decodeRoad(encode(good, road_payload_version - 1)));
    EXPECT_FALSE(decodeRoad(encode(good).substr(0, 30)));
    EXPECT_FALSE(decodeRoad(encode(good) + "x"));
    RoadShape stray = good;
    stray.triangles[0].corners[2] = 4;
    EXPECT_FALSE(decodeRoad(encode(stray)));
    std::string unknown = encode(good);
    // The second surface code, after the version, anchor, vertices and triangles.
    const usize surface_at = 4 + 24 + 4 + (12 * 4) + 4 + (6 * 4) + 4 + 1;
    unknown[surface_at] = static_cast<char>(9);
    EXPECT_FALSE(decodeRoad(unknown));
    RoadShape lone = good;
    lone.lines.push_back(line(RoadLineKind::Edge, {{0.0, 0.0, 0.0}}));
    EXPECT_FALSE(decodeRoad(encode(lone)));
    RoadShape lost = good;
    lost.anchor = Vec3(std::nan(""), 0.0, 1.0);
    EXPECT_FALSE(decodeRoad(encode(lost)));
}

TEST(RoadMeshTest, AnAnchorIsLaidOnlyOnTheSurfaceItKeys) {
    // A sphere keys an anchor by its unit direction, a landscape by its point; each takes only its own.
    RoadShape off_sphere = square({0.0, 0.0}, {1.0, 1.0}, 0.0, RoadSurface::Minor, false, Vec3(1.0, 1.0, 0.0));
    ASSERT_TRUE(decodeRoad(encode(off_sphere))) << "decoding leaves the anchor to the surface";
    RoadMeshBuilder on_sphere(flat());
    EXPECT_FALSE(on_sphere.add(off_sphere));
    EXPECT_TRUE(on_sphere.add(square({0.0, 0.0}, {1.0, 1.0}, 0.0, RoadSurface::Minor)));

    const PlaneSurface plane(100.0);
    RoadMeshBuilder on_plane(RoadGround{&plane, [](const Vec3 &) { return 0.0; }, Vec3::Zero()});
    EXPECT_FALSE(on_plane.add(square({0.0, 0.0}, {1.0, 1.0}, 0.0, RoadSurface::Minor))) << "a direction is no point";
    EXPECT_FALSE(on_plane.add(square({0.0, 0.0}, {1.0, 1.0}, 0.0, RoadSurface::Minor, false, Vec3(60.0, 0.0, 0.0))))
        << "the point lies off the landscape";
    EXPECT_TRUE(on_plane.add(off_sphere));
}

TEST(RoadMeshTest, ALandscapesRoadStandsAtItsAnchorOnTheGroundWithXAndYItsEastAndNorth) {
    const PlaneSurface plane(1000.0);
    const Vec3 at(120.0, -40.0, 0.0);
    const Vec3 origin(100.0, -50.0, 0.0);
    const auto ground = [](const Vec3 &foot) { return 0.01 * foot.x(); };
    RoadShape road = square({0.0, 0.0}, {4.0, 2.0}, 0.0, RoadSurface::Major, false, at);
    road.lines.push_back(line(RoadLineKind::DeckEdge, {{0.0, 0.0, 3.0}, {4.0, 0.0, 3.0}}));
    RoadMeshBuilder builder(RoadGround{&plane, ground, origin});
    ASSERT_TRUE(builder.add(road));
    ASSERT_FALSE(builder.railings().empty());
    for (const RoadRailing &railing : builder.railings()) {
        EXPECT_TRUE(railing.up.isApprox(Vec3::UnitZ()));
    }
    auto mesh = std::move(builder).finish();
    ASSERT_TRUE(mesh) << mesh.unwrap_err();
    usize tops = 0;
    for (const Face &face : faces(mesh.unwrap(), origin)) {
        if (face.normal.z() < 0.9) {
            continue;
        }
        ++tops;
        for (const Vec3 &p : face.points) {
            EXPECT_GE(p.x(), at.x() - 1e-3);
            EXPECT_LE(p.x(), at.x() + 4.0 + 1e-3);
            EXPECT_GE(p.y(), at.y() - 1e-3);
            EXPECT_LE(p.y(), at.y() + 2.0 + 1e-3);
            EXPECT_NEAR(p.z(), ground(p) + 0.06, 1e-3) << "the road stands on the ground under it";
        }
    }
    EXPECT_GT(tops, 0U);
}

TEST(RoadMeshTest, ARoadStandsOnTheHigherOfTheGroundAndItsGrade) {
    const auto top = [](const Grown &grown) {
        std::vector<f64> heights;
        for (const Face &face : grown.faces) {
            for (const Vec3 &p : face.points) {
                heights.push_back(heightOf(p));
            }
        }
        return heights;
    };
    for (const auto &[ground, grade, expected] :
         std::vector<std::array<f64, 3>>{{0.0, 0.0, 0.06}, {1.0, 0.0, 1.06}, {0.0, 2.0, 2.06}}) {
        const std::vector<f64> heights =
            top(grow({square({0.0, 0.0}, {4.0, 4.0}, grade, RoadSurface::Major)}, flat(ground)));
        ASSERT_FALSE(heights.empty());
        for (const f64 h : heights) {
            EXPECT_NEAR(h, expected, 1e-3);
        }
    }
}

TEST(RoadMeshTest, ARoadFollowsCurvedGroundBetweenTheServersVerticesWithoutCracks) {
    // A ground bowed up 0.16 m over the middle of an 8 m triangle, as a hill bows it.
    const Plane plane(anchor);
    const auto bowed = [plane](const Vec3 &direction) {
        const Vec2 p = plane.project(direction);
        return 0.16 * (1.0 - (std::pow(p.x() - 4.0, 2.0) + std::pow(p.y() - 4.0, 2.0)) / 32.0);
    };
    const Grown grown = grow({square({0.0, 0.0}, {8.0, 8.0}, 0.0, RoadSurface::Minor)},
                             RoadGround{&sphereSurface(), bowed, anchor * radius});
    // Every edge is shared by two faces or lies on the square's outline.
    std::map<std::pair<std::array<i64, 2>, std::array<i64, 2>>, usize> edges;
    const auto key = [&](const Vec3 &p) {
        const Vec2 q = plane.project(p.normalized());
        return std::array<i64, 2>{std::llround(q.x() * 1000.0), std::llround(q.y() * 1000.0)};
    };
    for (const Face &face : grown.faces) {
        for (usize k = 0; k < face.points.size(); ++k) {
            auto a = key(face.points[k]);
            auto b = key(face.points[(k + 1) % face.points.size()]);
            ++edges[std::minmax(a, b)];
        }
        Vec3 centre = Vec3::Zero();
        for (const Vec3 &p : face.points) {
            centre += p / 3.0;
        }
        EXPECT_GT(heightOf(centre), bowed(centre.normalized()) + 0.04);
    }
    for (const auto &[edge, count] : edges) {
        const bool outline = (edge.first[0] == edge.second[0] && (edge.first[0] == 0 || edge.first[0] == 8000)) ||
                             (edge.first[1] == edge.second[1] && (edge.first[1] == 0 || edge.first[1] == 8000));
        EXPECT_EQ(count, outline ? 1U : 2U);
    }
}

TEST(RoadMeshTest, SidewalksStandOnKerbsFacingTheCarriageway) {
    RoadShape road = square({0.0, 0.0}, {4.0, 2.0}, 0.0, RoadSurface::Minor);
    RoadShape walk = square({0.0, 2.0}, {4.0, 4.0}, 0.0, RoadSurface::Sidewalk);
    // The kerb runs east, the sidewalk on its left.
    walk.lines.push_back(line(RoadLineKind::Kerb, {{0.0, 2.0, 0.0}, {4.0, 2.0, 0.0}}, true));
    const Grown grown = grow({road, walk}, flat());
    const Plane plane(anchor);
    bool kerb_face = false;
    for (const Face &face : grown.faces) {
        if (face.slot == road_paving_slot && facesUp(face)) {
            for (const Vec3 &p : face.points) {
                EXPECT_NEAR(heightOf(p), 0.06 + 0.12, 1e-3);
            }
        }
        // The kerb's face looks south, over the carriageway.
        if (face.slot == road_kerb_slot && face.normal.dot(-plane.north) > 0.9) {
            kerb_face = true;
            f64 high = -1e9;
            for (const Vec3 &p : face.points) {
                high = std::max(high, heightOf(p));
            }
            EXPECT_NEAR(high, 0.06 + 0.12 + 0.01, 1e-3);
        }
    }
    EXPECT_TRUE(kerb_face);
}

TEST(RoadMeshTest, AKerbOnADeckStopsUnderItsRoadNotAtTheGroundFarBelow) {
    RoadShape road = square({0.0, 0.0}, {4.0, 2.0}, 6.0, RoadSurface::Minor, true);
    RoadShape walk = square({0.0, 2.0}, {4.0, 4.0}, 6.0, RoadSurface::Sidewalk, true);
    walk.lines.push_back(line(RoadLineKind::Kerb, {{0.0, 2.0, 6.0}, {4.0, 2.0, 6.0}}, true));
    const Grown grown = grow({road, walk}, flat());
    for (const Face &face : grown.faces) {
        if (face.slot != road_kerb_slot) {
            continue;
        }
        for (const Vec3 &p : face.points) {
            // No lower than the deck's underside, the kerb's slab.
            EXPECT_GT(heightOf(p), 6.06 - 0.5 - 1e-3);
        }
    }
}

TEST(RoadMeshTest, ADeckHasAnUndersideAFasciaRailingsAndAWalkableTop) {
    RoadShape deck = square({0.0, 0.0}, {10.0, 4.0}, 2.0, RoadSurface::Minor, true);
    deck.lines.push_back(line(RoadLineKind::DeckEdge, {{0.0, 0.0, 2.0}, {5.0, 0.0, 2.0}, {10.0, 0.0, 2.0}}));
    deck.lines.push_back(line(RoadLineKind::Pier, {{5.0, 0.5, 2.0}, {5.0, 3.5, 2.0}}));
    deck.lines.push_back(line(RoadLineKind::Abutment, {{0.0, 4.0, 2.0}, {0.0, 0.0, 2.0}}));
    const Grown grown = grow({deck}, flat());
    usize undersides = 0;
    f64 lowest = 1e9;
    for (const Face &face : grown.faces) {
        for (const Vec3 &p : face.points) {
            lowest = std::min(lowest, heightOf(p));
        }
        if (facesDown(face)) {
            ++undersides;
            for (const Vec3 &p : face.points) {
                EXPECT_NEAR(heightOf(p), 2.06 - 0.5, 1e-3);
            }
        }
    }
    EXPECT_EQ(undersides, grown.decks.size());
    // The pier and abutment stand on footings below the ground.
    EXPECT_NEAR(lowest, -1.0, 1e-3);
    ASSERT_EQ(grown.railings.size(), 2U);
    const Plane plane(anchor);
    for (const RoadRailing &railing : grown.railings) {
        EXPECT_NEAR(heightOf(railing.from + (anchor * radius)), 2.06, 1e-3);
        // Inset onto the deck, which is on the edge's left, north of it.
        EXPECT_NEAR(plane.project((railing.from + (anchor * radius)).normalized()).y(), 0.2, 1e-3);
        EXPECT_GT(railing.up.dot(anchor), 0.999);
    }
    // Split to follow the ground, covering the deck's 40 square meters.
    ASSERT_GT(grown.decks.size(), 2U);
    f64 area = 0.0;
    for (const RoadDeckTriangle &triangle : grown.decks) {
        area += 0.5 * (triangle[1] - triangle[0]).cross(triangle[2] - triangle[0]).norm();
    }
    EXPECT_NEAR(area, 40.0, 1e-2);
    for (const RoadDeckTriangle &triangle : grown.decks) {
        for (const Vec3 &p : triangle) {
            EXPECT_NEAR(heightOf(p), 2.06, 1e-3);
        }
    }
}

TEST(RoadMeshTest, CentreDashesRunOnAcrossChunks) {
    RoadShape a = square({0.0, -3.0}, {9.0, 3.0}, 0.0, RoadSurface::Major);
    a.lines.push_back(line(RoadLineKind::Dashed, {{0.0, 0.0, 0.0}, {7.5, 0.0, 0.0}}, false, 0.0));
    RoadShape b = square({7.5, -3.0}, {18.0, 3.0}, 0.0, RoadSurface::Major);
    b.lines.push_back(line(RoadLineKind::Dashed, {{7.5, 0.0, 0.0}, {18.0, 0.0, 0.0}}, false, 7.5));
    const Grown grown = grow({a, b}, flat());
    const Plane plane(anchor);
    std::vector<std::pair<f64, f64>> dashes;
    for (const Face &face : grown.faces) {
        if (face.slot != road_marking_slot) {
            continue;
        }
        f64 lo = 1e9;
        f64 hi = -1e9;
        for (const Vec3 &p : face.points) {
            const f64 x = plane.project(p.normalized()).x();
            lo = std::min(lo, x);
            hi = std::max(hi, x);
        }
        dashes.emplace_back(lo, hi);
    }
    std::sort(dashes.begin(), dashes.end());
    ASSERT_EQ(dashes.size(), 2U);
    EXPECT_NEAR(dashes[0].first, 0.0, 1e-3);
    EXPECT_NEAR(dashes[0].second, 3.0, 1e-3);
    EXPECT_NEAR(dashes[1].first, 9.0, 1e-3);
    EXPECT_NEAR(dashes[1].second, 12.0, 1e-3);
}

TEST(RoadMeshTest, ChunksAnchoredApartMeetExactly) {
    // Two chunks sharing the edge x = 32 of the first's plane, the second anchored 32 m east.
    const Plane plane(anchor);
    const f64 far = 32.0;
    const Vec3 east_dir = (plane.up + (plane.east * (far / radius))).normalized();
    const Plane other(east_dir);
    const RoadShape west = square({0.0, 0.0}, {far, 4.0}, 0.0, RoadSurface::Minor);
    // The second's corners at the first's x = 32, y = 0 and 4, projected onto its plane.
    const Vec2 p0 = other.project((plane.up + (plane.east * (far / radius))).normalized());
    const Vec2 p1 = other.project((plane.up + ((plane.east * far) + (plane.north * 4.0)) / radius).normalized());
    RoadShape east;
    east.anchor = east_dir;
    east.vertices = {
        {p0.x(), p0.y(), 0.0}, {p0.x() + 8.0, p0.y(), 0.0}, {p1.x() + 8.0, p1.y(), 0.0}, {p1.x(), p1.y(), 0.0}};
    east.triangles = {{{0, 1, 2}, RoadSurface::Minor, false}, {{0, 2, 3}, RoadSurface::Minor, false}};
    EXPECT_NEAR(p0.norm(), 0.0, 1e-6);
    const Grown grown = grow({west, east}, flat());
    std::vector<Vec3> west_edge;
    std::vector<Vec3> east_edge;
    for (const Face &face : grown.faces) {
        Vec3 centre = Vec3::Zero();
        for (const Vec3 &p : face.points) {
            centre += p / static_cast<f64>(face.points.size());
        }
        const bool eastern = plane.project(centre.normalized()).x() > far;
        for (const Vec3 &p : face.points) {
            if (std::abs(plane.project(p.normalized()).x() - far) < 1e-3) {
                (eastern ? east_edge : west_edge).push_back(p);
            }
        }
    }
    ASSERT_FALSE(west_edge.empty());
    ASSERT_FALSE(east_edge.empty());
    for (const Vec3 &p : west_edge) {
        f64 best = 1e9;
        for (const Vec3 &q : east_edge) {
            best = std::min(best, (p - q).norm());
        }
        EXPECT_LT(best, 2e-3);
    }
}

} // namespace
} // namespace pcg
} // namespace pcg
} // namespace vernon

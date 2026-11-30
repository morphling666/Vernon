#include "pcg/mesh/building_mesh.h"

#include "geometry/surface_mesh/mesh_attributes.h"

#include <Eigen/LU>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <set>

namespace vernon {
namespace pcg {
namespace pcg {
namespace {

namespace attributes = geometry::attributes;

/// A payload laid out as engine/location/placement/buildings.py's BuildingPayload serializes.
std::string payload(i32 version, u8 kind, u8 levels, u8 roof, u8 front, u32 seed, const std::vector<f32> &ring,
                    const std::vector<f32> &lot = {}, std::array<u8, 3> fences = {}) {
    std::string out;
    const auto put = [&out](const auto &value) { out.append(reinterpret_cast<const char *>(&value), sizeof(value)); };
    put(version);
    put(kind);
    put(levels);
    put(roof);
    put(front);
    put(seed);
    for (const std::vector<f32> *values : {&ring, &lot}) {
        put(static_cast<i32>(values->size()));
        for (const f32 value : *values) {
            put(value);
        }
    }
    for (const u8 value : fences) {
        put(value);
    }
    return out;
}

std::vector<Eigen::Vector2d> rectangle(f64 along, f64 across) {
    return {{-along / 2, -across / 2}, {along / 2, -across / 2}, {along / 2, across / 2}, {-along / 2, across / 2}};
}

BuildingShape shapeOf(BuildingKind kind, u32 levels, RoofKind roof, std::vector<Eigen::Vector2d> ring) {
    BuildingShape shape;
    shape.kind = kind;
    shape.levels = levels;
    shape.roof = roof;
    shape.seed = 1234;
    shape.ring = std::move(ring);
    shape.front = 0U;
    return shape;
}

BuildingModel model(const BuildingShape &shape) {
    auto built = buildingModel(shape);
    EXPECT_TRUE(built) << built.unwrap_err();
    return std::move(built).unwrap();
}

geometry::SurfaceMesh grown(const BuildingShape &shape) { return model(shape).mesh; }

/// A site-frame point (x left, y up, z along the heading) on the footprint's plane.
Eigen::Vector2d footprintPoint(const Eigen::Vector3f &p) { return {p.z(), p.x()}; }

f64 topHeight(const geometry::SurfaceMesh &mesh) {
    f64 top = -1e9;
    for (const Eigen::Vector3f &p : mesh.positions()) {
        top = std::max(top, static_cast<f64>(p.y()));
    }
    return top;
}

TEST(BuildingMeshTest, DecodesThePayloadTheServerWrites) {
    const std::string data = payload(2, 1, 5, 0, 2, 77, {0, 0, 10, 0, 10, 8, 0, 8});
    auto decoded = decodeBuilding(data);
    ASSERT_TRUE(decoded) << decoded.unwrap_err();
    const BuildingShape &shape = decoded.unwrap();
    EXPECT_EQ(shape.kind, BuildingKind::Apartments);
    EXPECT_EQ(shape.levels, 5U);
    EXPECT_EQ(shape.roof, RoofKind::Flat);
    EXPECT_EQ(shape.seed, 77U);
    ASSERT_TRUE(shape.front);
    EXPECT_EQ(*shape.front, 2U);
    ASSERT_EQ(shape.ring.size(), 4U);
    EXPECT_EQ(shape.ring[2], Eigen::Vector2d(10, 8));
    EXPECT_FALSE(shape.lot);

    EXPECT_FALSE(decodeBuilding(payload(2, 1, 5, 0, 255, 77, {0, 0, 10, 0, 10, 8, 0, 8})).unwrap().front);
    EXPECT_FALSE(decodeBuilding(payload(1, 1, 5, 0, 2, 77, {0, 0, 10, 0, 10, 8})));
    EXPECT_FALSE(decodeBuilding(payload(2, 9, 5, 0, 2, 77, {0, 0, 10, 0, 10, 8})));
    EXPECT_FALSE(decodeBuilding(payload(2, 1, 5, 0, 7, 77, {0, 0, 10, 0, 10, 8})));
    EXPECT_FALSE(decodeBuilding(payload(2, 1, 5, 0, 2, 77, {0, 0, 10, 0})));
    EXPECT_FALSE(decodeBuilding(data.substr(0, data.size() - 1)));
    EXPECT_FALSE(decodeBuilding(data + "x"));
}

TEST(BuildingMeshTest, DecodesAHousesLotAndItsFences) {
    const std::vector<f32> ring{-4, -3, 4, -3, 4, 3, -4, 3};
    auto decoded = decodeBuilding(payload(2, 0, 1, 1, 0, 9, ring, {-8, -9, 8, 12}, {1, 2, 0b1011}));
    ASSERT_TRUE(decoded) << decoded.unwrap_err();
    ASSERT_TRUE(decoded.unwrap().lot);
    const BuildingLot &lot = *decoded.unwrap().lot;
    EXPECT_EQ(lot.min, Eigen::Vector2d(-8, -9));
    EXPECT_EQ(lot.max, Eigen::Vector2d(8, 12));
    EXPECT_EQ(lot.front, LotFence::Picket);
    EXPECT_EQ(lot.rest, LotFence::Hedge);
    EXPECT_EQ(lot.sides, 0b1011U);

    EXPECT_FALSE(decodeBuilding(payload(2, 0, 1, 1, 0, 9, ring, {-8, -9, 8}, {1, 2, 1})));
    EXPECT_FALSE(decodeBuilding(payload(2, 0, 1, 1, 0, 9, ring, {8, -9, -8, 12}, {1, 2, 1})));
    EXPECT_FALSE(decodeBuilding(payload(2, 0, 1, 1, 0, 9, ring, {-8, -9, 8, 12}, {3, 2, 1})));
    EXPECT_FALSE(decodeBuilding(payload(2, 0, 1, 1, 0, 9, ring, {-8, -9, 8, 12}, {1, 2, 16})));
}

TEST(BuildingMeshTest, PanesLayOutTheirRoomsFrontWallAndTexturesContinueAcrossWalls) {
    const geometry::SurfaceMesh mesh = grown(shapeOf(BuildingKind::Apartments, 3, RoofKind::Hipped, rectangle(20, 10)));
    const auto &slots = mesh.attributes().get(attributes::material_slot).expect("slots").get();
    const auto &uvs = mesh.attributes().get(attributes::uv0).expect("uvs").get();
    usize panes = 0;
    std::set<i32> variants;
    for (const geometry::FaceIndex face : mesh.faces()) {
        if (slots[face.value] != building_window_slot) {
            continue;
        }
        ++panes;
        for (const geometry::CornerIndex corner : mesh.faceCorners(face)) {
            const Eigen::Vector2f uv = uvs[corner.value];
            const f32 variant = std::floor(uv.x() / 2.0F);
            variants.insert(static_cast<i32>(variant));
            // Inside the room's front wall: the bay across and the floor up.
            EXPECT_GE(uv.x() - (2.0F * variant), 0.0F);
            EXPECT_LE(uv.x() - (2.0F * variant), 1.0F);
            EXPECT_GE(uv.y(), 0.0F);
            EXPECT_LE(uv.y(), 1.0F);
        }
    }
    EXPECT_GT(panes, 20U);
    EXPECT_GT(variants.size(), 10U);
    // Plaster uvs are the building frame's coordinates over the texture's 4 m, so one wall's grid cells share a
    // plane of uvs: v is the height over 4 m everywhere.
    for (const geometry::FaceIndex face : mesh.faces()) {
        if (slots[face.value] != building_plaster_slot) {
            continue;
        }
        for (const geometry::CornerIndex corner : mesh.faceCorners(face)) {
            const Eigen::Vector3f &p = mesh.positions()[mesh.cornerPoint(corner).value];
            const Eigen::Vector3f n = mesh.attributes().get(attributes::normal).expect("normals").get()[corner.value];
            if (std::abs(n.y()) < 1e-3F) {
                EXPECT_NEAR(uvs[corner.value].y(), p.y() / 4.0F, 1e-4F);
            }
        }
    }
}

TEST(BuildingMeshTest, WallsOnTheFootprintFaceOutAndOpeningsAreGlazed) {
    const std::vector<Eigen::Vector2d> l_shape{{0, 0}, {24, 0}, {24, 10}, {10, 10}, {10, 20}, {0, 20}};
    for (const BuildingKind kind : {BuildingKind::House, BuildingKind::Apartments, BuildingKind::Civic}) {
        const geometry::SurfaceMesh mesh = grown(shapeOf(kind, 3, RoofKind::Flat, l_shape));
        const auto &normals = mesh.attributes().get(attributes::normal).expect("normals").get();
        const auto &slots = mesh.attributes().get(attributes::material_slot).expect("slots").get();
        usize walls = 0;
        usize glass = 0;
        for (const geometry::FaceIndex face : mesh.faces()) {
            glass += slots[face.value] == building_window_slot ? 1 : 0;
            Eigen::Vector3f center = Eigen::Vector3f::Zero();
            f32 count = 0.0F;
            for (const geometry::CornerIndex corner : mesh.faceCorners(face)) {
                center += mesh.positions()[mesh.cornerPoint(corner).value];
                count += 1.0F;
            }
            center /= count;
            const Eigen::Vector3f n = normals[(*mesh.faceCorners(face).begin()).value];
            if (std::abs(n.y()) > 1e-3F || center.y() < 0.5F) {
                continue;
            }
            // A face lying on a footprint edge is a wall, a gable or a parapet; it must face away from the inside.
            const Eigen::Vector2d at = footprintPoint(center);
            for (usize i = 0; i < l_shape.size(); ++i) {
                const Eigen::Vector2d a = l_shape[i];
                const Eigen::Vector2d d = l_shape[(i + 1) % l_shape.size()] - a;
                const f64 t = std::clamp((at - a).dot(d) / d.squaredNorm(), 0.0, 1.0);
                if ((a + (t * d) - at).norm() < 1e-3) {
                    const Eigen::Vector2d out(d.y(), -d.x());
                    EXPECT_GT(footprintPoint(n).dot(out.normalized()), 0.99)
                        << static_cast<u32>(kind) << " edge " << i << " at " << center.transpose();
                    ++walls;
                }
            }
        }
        EXPECT_GT(walls, 30U) << static_cast<u32>(kind);
        EXPECT_GT(glass, 10U) << static_cast<u32>(kind);
    }
}

usize roofFaces(const geometry::SurfaceMesh &mesh) {
    const auto &normals = mesh.attributes().get(attributes::normal).expect("normals").get();
    usize count = 0;
    for (const geometry::FaceIndex face : mesh.faces()) {
        const f32 up = normals[(*mesh.faceCorners(face).begin()).value].y();
        count += up > 0.5F && up < 0.99F ? 1 : 0;
    }
    return count;
}

TEST(BuildingMeshTest, RectanglesAndOrthogonalWingsArePitchedAndLevelsSetTheHeight) {
    const geometry::SurfaceMesh gabled = grown(shapeOf(BuildingKind::House, 2, RoofKind::Gabled, rectangle(10, 8)));
    const geometry::SurfaceMesh hipped = grown(shapeOf(BuildingKind::House, 2, RoofKind::Hipped, rectangle(10, 8)));
    // Two 2.9 m floors on a 0.45 m plinth, then a ridge 4 m in at 30 to 40 degrees.
    const f64 walls = 0.45 + (2 * 2.9);
    const f64 min_slope = std::tan(30.0 * 3.14159265 / 180.0);
    for (const geometry::SurfaceMesh *roofed : {&gabled, &hipped}) {
        EXPECT_GT(topHeight(*roofed), walls + (4.0 * min_slope));
    }
    // Each of the four corners turns in three smoothly shaded strips per floor.
    const auto &normals = hipped.attributes().get(attributes::normal).expect("normals").get();
    usize curved = 0;
    for (const geometry::FaceIndex face : hipped.faces()) {
        const auto corners = hipped.faceCorners(face);
        const Eigen::Vector3f first = normals[(*corners.begin()).value];
        bool bends = false;
        for (const geometry::CornerIndex corner : corners) {
            bends = bends || (normals[corner.value] - first).norm() > 0.1F;
        }
        curved += bends ? 1 : 0;
    }
    EXPECT_EQ(curved, 4U * 3U * 2U);
    // An L, slightly skewed as a traced footprint is, roofs as two 6 m wide hipped wings of four faces each.
    const std::vector<Eigen::Vector2d> l_shape{{0, 0}, {12, 0.2}, {12, 6}, {6, 6}, {6.1, 12}, {0, 12}};
    const geometry::SurfaceMesh winged = grown(shapeOf(BuildingKind::House, 2, RoofKind::Gabled, l_shape));
    EXPECT_GE(roofFaces(winged), 8U);
    EXPECT_GT(topHeight(winged), walls + (3.0 * min_slope));
    std::vector<Eigen::Vector2d> hexagon;
    for (int i = 0; i < 6; ++i) {
        hexagon.emplace_back(8.0 * std::cos(i * 3.14159265 / 3.0), 8.0 * std::sin(i * 3.14159265 / 3.0));
    }
    const geometry::SurfaceMesh flat = grown(shapeOf(BuildingKind::House, 2, RoofKind::Gabled, hexagon));
    EXPECT_EQ(roofFaces(flat), 0U);
    EXPECT_NEAR(topHeight(flat), walls + 0.7, 1e-3);
    const geometry::SurfaceMesh tall = grown(shapeOf(BuildingKind::Apartments, 6, RoofKind::Flat, rectangle(40, 8)));
    EXPECT_GT(topHeight(tall), 0.5 + (6 * 2.9) + 0.7);
}

TEST(BuildingMeshTest, GreenhousesRoofTheirRectangleInGlassSpans) {
    const geometry::SurfaceMesh mesh = grown(shapeOf(BuildingKind::Greenhouse, 1, RoofKind::Spans, rectangle(60, 32)));
    const auto &slots = mesh.attributes().get(attributes::material_slot).expect("slots").get();
    const auto &normals = mesh.attributes().get(attributes::normal).expect("normals").get();
    usize sloped_glass = 0;
    for (const geometry::FaceIndex face : mesh.faces()) {
        const f32 up = normals[(*mesh.faceCorners(face).begin()).value].y();
        sloped_glass += slots[face.value] == building_glass_slot && up > 0.5F && up < 0.99F ? 1 : 0;
    }
    // 32 m across in spans of about 6.4 m, two panes each.
    EXPECT_EQ(sloped_glass, 10U);
    EXPECT_LT(topHeight(mesh), 0.15 + 3.0 + 2.0);
}

TEST(BuildingMeshTest, ClockwiseFootprintsAndSeedsGrowTheSameBuilding) {
    BuildingShape shape = shapeOf(BuildingKind::Apartments, 4, RoofKind::Flat, rectangle(30, 12));
    const geometry::SurfaceMesh once = grown(shape);
    const geometry::SurfaceMesh again = grown(shape);
    ASSERT_EQ(once.positions().size(), again.positions().size());
    EXPECT_TRUE(std::equal(once.positions().begin(), once.positions().end(), again.positions().begin()));

    BuildingShape clockwise = shape;
    std::reverse(clockwise.ring.begin(), clockwise.ring.end());
    // Edge 0 of the original runs from point 0 to 1; reversed it is the edge from point 2 to 3.
    clockwise.front = 2U;
    const geometry::SurfaceMesh mirrored = grown(clockwise);
    EXPECT_EQ(mirrored.faceCount(), once.faceCount());
    EXPECT_NEAR(topHeight(mirrored), topHeight(once), 1e-4);

    shape.ring = {{0, 0}, {0.5, 0}, {0.5, 0.5}};
    EXPECT_FALSE(buildingModel(shape));
}

/// The distance from footprint point `p` to the outline `ring`.
f64 outlineDistance(const std::vector<Eigen::Vector2d> &ring, const Eigen::Vector2d &p) {
    f64 nearest = 1e9;
    for (usize i = 0; i < ring.size(); ++i) {
        const Eigen::Vector2d a = ring[i];
        const Eigen::Vector2d d = ring[(i + 1) % ring.size()] - a;
        const f64 s = std::clamp((p - a).dot(d) / d.squaredNorm(), 0.0, 1.0);
        nearest = std::min(nearest, (a + (s * d) - p).norm());
    }
    return nearest;
}

usize countOf(const std::vector<BuildingPart> &parts, BuildingModule module) {
    return static_cast<usize>(
        std::count_if(parts.begin(), parts.end(), [&](const BuildingPart &part) { return part.module == module; }));
}

TEST(BuildingMeshTest, KitModulesStandOnTheWallsFacingOutAndTheSameEveryTime) {
    const std::vector<Eigen::Vector2d> ring = rectangle(12, 8);
    BuildingShape shape = shapeOf(BuildingKind::House, 2, RoofKind::Gabled, ring);
    const BuildingModel built = model(shape);
    const std::vector<BuildingPart> &parts = built.parts;
    ASSERT_FALSE(parts.empty());
    for (const BuildingPart &part : parts) {
        EXPECT_TRUE((part.axes.transpose() * part.axes).isIdentity(1e-9));
        EXPECT_NEAR(part.axes.determinant(), 1.0, 1e-9);
        // Up is the site's +y; the front is horizontal and points away from the footprint.
        EXPECT_TRUE(part.axes.col(1).isApprox(Eigen::Vector3d::UnitY()));
        const Eigen::Vector2d at(part.position.z(), part.position.x());
        const Eigen::Vector2d front(part.axes.col(2).z(), part.axes.col(2).x());
        const f64 off = outlineDistance(ring, at);
        const bool pipe = part.module == BuildingModule::Downpipe || part.module == BuildingModule::DownpipeHead ||
                          part.module == BuildingModule::DownpipeShoe;
        // Corners round 0.3 m in, so a pipe near one stands a little farther off the outline.
        EXPECT_NEAR(off, pipe ? 0.1 : 0.0, pipe ? 0.05 : 1e-6) << static_cast<u32>(part.module);
        EXPECT_GT(at.dot(front), 0.0) << static_cast<u32>(part.module);
    }
    // Every window has a sill; a downpipe on each eave side is its shoe, pipe and head.
    EXPECT_GE(countOf(parts, BuildingModule::Sill), 8U);
    EXPECT_EQ(countOf(parts, BuildingModule::DownpipeHead), 2U);
    EXPECT_EQ(countOf(parts, BuildingModule::Downpipe), 2U);
    EXPECT_EQ(countOf(parts, BuildingModule::DownpipeShoe), 2U);
    for (const BuildingPart &part : parts) {
        if (part.module == BuildingModule::Downpipe) {
            // Stretched from the shoe on the ground to the head under the gutter, below the eave.
            EXPECT_GT(part.scale.y(), 4.0);
            EXPECT_LT(part.position.y() + part.scale.y(), 0.45 + (2 * 2.9));
        }
        if (part.module == BuildingModule::Shutter) {
            ASSERT_TRUE(part.tint);
        }
    }
    const BuildingModel again = model(shape);
    ASSERT_EQ(again.parts.size(), parts.size());
    for (usize i = 0; i < parts.size(); ++i) {
        EXPECT_EQ(again.parts[i].module, parts[i].module);
        EXPECT_TRUE(again.parts[i].position == parts[i].position);
    }
}

TEST(BuildingMeshTest, EntrancesStayBelowTheGutterOverTheDoorAndSeedsVaryThem) {
    usize porches = 0;
    usize canopies = 0;
    for (u32 seed = 0; seed < 40; ++seed) {
        // A one-floor hipped house has an eave over every wall, too low for a porch or canopy.
        BuildingShape low = shapeOf(BuildingKind::House, 1, RoofKind::Hipped, rectangle(12, 8));
        low.seed = seed;
        const BuildingModel bungalow = model(low);
        EXPECT_EQ(countOf(bungalow.parts, BuildingModule::Porch), 0U);
        EXPECT_EQ(countOf(bungalow.parts, BuildingModule::Canopy), 0U);

        BuildingShape tall = shapeOf(BuildingKind::House, 2, RoofKind::Hipped, rectangle(12, 8));
        tall.seed = seed;
        const BuildingModel house = model(tall);
        const usize porch = countOf(house.parts, BuildingModule::Porch);
        EXPECT_LE(porch, 1U);
        porches += porch;
        canopies += countOf(house.parts, BuildingModule::Canopy);
    }
    EXPECT_GT(porches, 5U);
    EXPECT_GT(canopies, 5U);
}

TEST(BuildingMeshTest, WingsHangDownpipesOnlyOnTheirOutsideWalls) {
    const std::vector<Eigen::Vector2d> l_shape{{0, 0}, {14, 0}, {14, 7}, {7, 7}, {7, 14}, {0, 14}};
    for (u32 seed = 0; seed < 8; ++seed) {
        BuildingShape shape = shapeOf(BuildingKind::House, 2, RoofKind::Hipped, l_shape);
        shape.seed = seed;
        const BuildingModel built = model(shape);
        EXPECT_GE(countOf(built.parts, BuildingModule::DownpipeHead), 2U);
        for (const BuildingPart &part : built.parts) {
            if (part.module != BuildingModule::DownpipeHead) {
                continue;
            }
            const Eigen::Vector2d at(part.position.z(), part.position.x());
            EXPECT_NEAR(outlineDistance(l_shape, at), 0.1, 0.05);
            // Outside the footprint: stepping back toward the wall reaches it before going in.
            const Eigen::Vector2d front(part.axes.col(2).z(), part.axes.col(2).x());
            const Eigen::Vector2d inside = at - (front * 0.3);
            EXPECT_TRUE(inside.x() > 0.0 && inside.y() > 0.0 && (inside.x() < 7.0 || inside.y() < 7.0));
        }
    }
}

bool isLotModule(BuildingModule module) {
    return static_cast<u32>(module) >= static_cast<u32>(BuildingModule::LotFence);
}

/// A 12 x 8 house fronting -y, on a lot reaching 6 m in front of it, 3.5 m either side and 7 m behind.
BuildingShape lotHouse(u32 seed, LotFence front, LotFence rest, u8 sides) {
    BuildingShape shape = shapeOf(BuildingKind::House, 2, RoofKind::Gabled, rectangle(12, 8));
    shape.seed = seed;
    shape.lot = BuildingLot{{-9.5, -10.0}, {9.5, 11.0}, front, rest, sides};
    return shape;
}

TEST(BuildingMeshTest, ALotsDressingStaysOnTheLotAndOffTheHouse) {
    usize gates = 0;
    usize stones = 0;
    usize beds = 0;
    usize trees = 0;
    for (u32 seed = 0; seed < 24; ++seed) {
        const BuildingShape shape = lotHouse(seed, LotFence::Picket, LotFence::Picket, 0xF);
        const BuildingModel built = model(shape);
        BuildingShape bare = shape;
        bare.lot = none;
        const BuildingModel house = model(bare);
        // Dressing draws from a stream of its own, so the house is the one it would be without a lot.
        usize own = 0;
        for (const BuildingPart &part : built.parts) {
            if (isLotModule(part.module)) {
                const Eigen::Vector2d at(part.position.z(), part.position.x());
                EXPECT_TRUE(at.x() > -9.5 && at.x() < 9.5 && at.y() > -10.0 && at.y() < 11.0)
                    << static_cast<u32>(part.module);
                EXPECT_FALSE(std::abs(at.x()) < 6.0 && std::abs(at.y()) < 4.0) << static_cast<u32>(part.module);
                EXPECT_TRUE(part.axes.col(1).isApprox(Eigen::Vector3d::UnitY()));
            } else {
                ASSERT_LT(own, house.parts.size());
                EXPECT_EQ(part.module, house.parts[own].module);
                EXPECT_TRUE(part.position == house.parts[own].position);
                ++own;
            }
        }
        EXPECT_EQ(own, house.parts.size());
        gates += countOf(built.parts, BuildingModule::LotGate);
        stones += countOf(built.parts, BuildingModule::LotStone);
        beds += countOf(built.parts, BuildingModule::LotFlowerBedWarm) +
                countOf(built.parts, BuildingModule::LotFlowerBedCool);
        trees += countOf(built.parts, BuildingModule::LotTree);
        EXPECT_GT(countOf(built.parts, BuildingModule::LotFencePost), 8U);
    }
    // A door on the front wall gets a gate opposite it and a path of stones to it.
    EXPECT_EQ(gates, 24U);
    EXPECT_GT(stones, 24U * 3U);
    EXPECT_GT(beds, 0U);
    EXPECT_GT(trees, 0U);
}

TEST(BuildingMeshTest, TheGateMeetsThePathAndFenceSectionsSplitEachRunEvenly) {
    for (u32 seed = 0; seed < 12; ++seed) {
        const BuildingModel built = model(lotHouse(seed, LotFence::Picket, LotFence::Picket, 0xF));
        const auto gate = std::find_if(built.parts.begin(), built.parts.end(),
                                       [](const BuildingPart &part) { return part.module == BuildingModule::LotGate; });
        ASSERT_NE(gate, built.parts.end());
        // On the front fence line, 0.25 m in from the lot's edge, facing out of it.
        EXPECT_NEAR(gate->position.x(), -10.0 + 0.25, 1e-9);
        EXPECT_TRUE(gate->axes.col(2).isApprox(-Eigen::Vector3d::UnitX()));
        f64 nearest = 1e9;
        for (const BuildingPart &part : built.parts) {
            if (part.module == BuildingModule::LotStone) {
                // Every stone lies between the house and the gate, close to the line through it.
                EXPECT_LT(part.position.x(), -4.0);
                EXPECT_GT(part.position.x(), gate->position.x());
                EXPECT_NEAR(part.position.z(), gate->position.z(), 0.1);
                nearest = std::min(nearest, part.position.x() - gate->position.x());
            }
            if (part.module == BuildingModule::LotFence) {
                // Stretched or squeezed only a little, and stepped down onto the lowest ground it spans.
                EXPECT_GT(part.scale.x(), 0.7);
                EXPECT_LT(part.scale.x(), 1.4);
                ASSERT_TRUE(part.ground_reach);
                EXPECT_NEAR(*part.ground_reach, part.scale.x(), 1e-9);
            }
        }
        EXPECT_LT(nearest, 1.0);
    }
}

TEST(BuildingMeshTest, OnlyFencedSidesAreFencedAndHedgesHaveNoPosts) {
    // Only the front (min y, bit 0) and the left side (min x, bit 3) are fenced; both are hedges.
    const BuildingModel built = model(lotHouse(3, LotFence::Hedge, LotFence::Hedge, 0b1001));
    EXPECT_EQ(countOf(built.parts, BuildingModule::LotFence), 0U);
    EXPECT_EQ(countOf(built.parts, BuildingModule::LotFencePost), 0U);
    EXPECT_EQ(countOf(built.parts, BuildingModule::LotGate), 0U);
    ASSERT_GT(countOf(built.parts, BuildingModule::LotHedge), 0U);
    for (const BuildingPart &part : built.parts) {
        if (part.module != BuildingModule::LotHedge) {
            continue;
        }
        const Eigen::Vector2d at(part.position.z(), part.position.x());
        const bool front = std::abs(at.y() - (-10.0 + 0.45)) < 1e-9;
        const bool left = std::abs(at.x() - (-9.5 + 0.45)) < 1e-9;
        EXPECT_TRUE(front || left) << at.transpose();
    }

    const BuildingModel open = model(lotHouse(3, LotFence::None, LotFence::None, 0));
    EXPECT_EQ(countOf(open.parts, BuildingModule::LotHedge), 0U);
    EXPECT_EQ(countOf(open.parts, BuildingModule::LotFence), 0U);
    EXPECT_GT(countOf(open.parts, BuildingModule::LotStone), 0U);
}

TEST(BuildingMeshTest, BuildingsWithoutALotHaveNoLotModules) {
    for (u32 seed = 0; seed < 8; ++seed) {
        BuildingShape shape = shapeOf(BuildingKind::House, 2, RoofKind::Hipped, rectangle(12, 8));
        shape.seed = seed;
        for (const BuildingPart &part : model(shape).parts) {
            EXPECT_FALSE(isLotModule(part.module));
            EXPECT_FALSE(part.ground_reach);
        }
    }
}

} // namespace
} // namespace pcg
} // namespace pcg
} // namespace vernon

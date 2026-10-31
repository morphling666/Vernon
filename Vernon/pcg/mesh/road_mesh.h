#ifndef VERNON_SCENE_ROAD_MESH_H
#define VERNON_SCENE_ROAD_MESH_H

#include "geometry/surface_mesh/surface_mesh.h"
#include "pcg/terrain/terrain_surface.h"
#include "utils/types.h"

#include <array>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

namespace vernon {
namespace pcg {

/// The archetype of a road site's payload (frontend/python/engine/location/placement/roads.py's RoadPayload).
inline constexpr std::string_view road_archetype = "road";
inline constexpr i32 road_payload_version = 2;

/// What a road triangle draws (roads.py's RoadSurface): a carriageway by road class (dark asphalt on through roads,
/// lighter on residential streets, pale on service lanes, warm paving on shared streets), a sidewalk or paved island
/// on its kerb, or a crossing's bar over the carriageway.
enum class RoadSurface : u8 { Major = 0, Minor = 1, Lane = 2, Shared = 3, Sidewalk = 4, Island = 5, Marking = 6 };
/// Set on a surface code for a triangle on a bridge deck.
inline constexpr u8 road_deck_flag = 0x80;

/// What a road line draws (road_areas.py's LineKind). Lines run with the surface they bound on their left: a kerb
/// between the carriageway on the right and a raised surface on the left, the edge where a surface meets the ground on
/// the right, a deck's edge over the air with its railing, where a deck meets the ground, a pier across under a deck,
/// and dashed and double centre lines.
enum class RoadLineKind : u8 { Kerb = 0, Edge = 1, DeckEdge = 2, Abutment = 3, Pier = 4, Dashed = 5, Double = 6 };
/// Set on a line kind code for a line whose left surface stands on a kerb.
inline constexpr u8 road_raised_flag = 0x10;

/// The material slots of a road mesh. All take their color from the vertex colors, which tint the textured slots'
/// near-white textures; uvs are in meters over `road_slot_meters`, laid on the tangent plane, so neighbouring roads
/// continue each other's texture.
inline constexpr u32 road_asphalt_slot = 0;
inline constexpr u32 road_paving_slot = 1;
inline constexpr u32 road_kerb_slot = 2;
inline constexpr u32 road_marking_slot = 3;
inline constexpr u32 road_slot_count = 4;
inline constexpr std::array<const char *, road_slot_count> road_slot_names{"asphalt", "paving", "kerb", "marking"};
inline constexpr std::array<f64, road_slot_count> road_slot_meters{4.0, 2.0, 2.0, 1.0};

/// The kit part bridge railings are instanced from, a section `road_railing_m` long along x standing on y.
inline constexpr std::string_view road_railing_label = "bridge_railing";
inline constexpr f64 road_railing_m = 2.0;

struct RoadTriangle {
    std::array<u32, 3> corners{};
    RoadSurface surface{RoadSurface::Minor};
    bool deck{};
};

struct RoadLine {
    RoadLineKind kind{RoadLineKind::Edge};
    bool raised{};
    /// How far along its way a centre line starts, so dashes run on across chunks.
    f64 along{};
    /// x, y on the site's plane and the grade line's height above the datum.
    std::vector<Eigen::Vector3d> points;
};

/// A road site: a chunk of a region's road areas, in meters east (x) and north (y) on the plane touching the terrain
/// at `anchor` (`TerrainSurface::anchorPlane`). On a sphere east is the unit z axis cross the anchor and north the
/// anchor cross east, and a point (x, y) on the plane projects back onto the sphere along its ray from the centre,
/// exactly as the server projected it, so chunks anchored apart still meet. Heights are the grade line's: the ground's
/// base relief, lifted on bridges and their ramps.
struct RoadShape {
    /// The anchor as the terrain's surface keys it: on a sphere the unit direction from its centre, on a landscape its
    /// point, z 0.
    Eigen::Vector3d anchor = Eigen::Vector3d::UnitZ();
    /// x, y on the plane and height above the datum.
    std::vector<Eigen::Vector3d> vertices;
    /// Counterclockwise seen from above.
    std::vector<RoadTriangle> triangles;
    std::vector<RoadLine> lines;
};

/// The road a payload codes; why it is malformed otherwise.
Result<RoadShape, std::string> decodeRoad(std::string_view payload);

/// Where road meshes stand: the terrain's surface, the ground's height above its datum at a foot of it, and the frame
/// vertices are placed in, the surface's coordinates less `origin`. The surface must outlive the builder.
struct RoadGround {
    const TerrainSurface *surface{};
    std::function<f64(const Eigen::Vector3d &foot)> height;
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();
};

/// A straight run of bridge railing on a deck, its ends in the builder's frame, standing along `up`.
struct RoadRailing {
    Eigen::Vector3d from;
    Eigen::Vector3d to;
    Eigen::Vector3d up;
};

/// A bridge deck's walkable top, in the surface's coordinates.
using RoadDeckTriangle = std::array<Eigen::Vector3d, 3>;

/// Grows road sites into one mesh, so a tile draws its roads in a draw per slot. Faces carry flat normals, uvs, colors
/// and a road material slot. A road stands on the higher of the drawn ground and its grade line, so it never sinks
/// into coarser terrain than the server graded, and a deck stays level over the water below it.
class RoadMeshBuilder {
public:
    explicit RoadMeshBuilder(RoadGround ground);

    /// Adds `road`; why it lies on no plane of the ground's surface otherwise, adding nothing.
    Result<Unit, std::string> add(const RoadShape &road);
    /// The railings along the decks added, to instance `road_railing_label` along.
    const std::vector<RoadRailing> &railings() const { return railings_; }
    /// The tops of the decks added.
    const std::vector<RoadDeckTriangle> &decks() const { return decks_; }
    /// The roads added, or why none grew.
    Result<geometry::SurfaceMesh, std::string> finish() &&;

private:
    using Plane = SurfacePlane;

    void line(const Plane &plane, const RoadLine &line);
    /// A wall along `base` from `top` down to `bottom` per point, facing its right.
    void wall(const Plane &plane, const std::vector<Eigen::Vector2d> &base, const std::vector<f64> &top,
              const std::vector<f64> &bottom, const Eigen::Vector3f &color, u32 slot);
    /// A marking's strip from `a` to `b`, `half` to either side of the line between them, over the road standing `za`
    /// and `zb` high there.
    void stripe(const Plane &plane, const Eigen::Vector2d &a, const Eigen::Vector2d &b, f64 za, f64 zb, f64 half);

    Eigen::Vector3d point(const Plane &plane, const Eigen::Vector2d &p, f64 height) const;
    /// The surface's up under builder-frame point `p`.
    Eigen::Vector3d upAt(const Eigen::Vector3d &p) const;
    f64 groundAt(const Plane &plane, const Eigen::Vector2d &p) const;
    /// The height a road surface stands at over `p`, whose grade line is `grade` high.
    f64 roadAt(const Plane &plane, const Eigen::Vector2d &p, f64 grade) const;
    /// The polygon `corners` facing `facing`, reversed when it winds the other way; one without area is dropped.
    void face(std::vector<Eigen::Vector3d> corners, const Eigen::Vector3d &facing, const Eigen::Vector3f &color,
              u32 slot);

    RoadGround ground_;
    /// The plane touching the surface under `ground_.origin`, which uvs are laid on.
    Plane uv_plane_;
    std::vector<RoadRailing> railings_;
    std::vector<RoadDeckTriangle> decks_;
    std::vector<Eigen::Vector3f> positions_;
    std::vector<u32> sizes_;
    std::vector<geometry::PointIndex> corners_;
    std::vector<Eigen::Vector3f> normals_;
    std::vector<Eigen::Vector2f> uvs_;
    std::vector<Eigen::Vector4f> colors_;
    std::vector<u32> slots_;
};

} // namespace pcg
} // namespace vernon

#endif

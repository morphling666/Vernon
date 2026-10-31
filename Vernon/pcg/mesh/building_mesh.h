#ifndef VERNON_SCENE_BUILDING_MESH_H
#define VERNON_SCENE_BUILDING_MESH_H

#include "geometry/surface_mesh/surface_mesh.h"
#include "utils/types.h"

#include <array>
#include <string>
#include <string_view>
#include <vector>

namespace vernon {
namespace pcg {

/// The archetype of a building site's payload (frontend/python/engine/location/placement/buildings.py's
/// BuildingPayload).
inline constexpr std::string_view building_archetype = "building";
inline constexpr i32 building_payload_version = 2;

/// What a footprint grows into. The server picks it from the OSM tags; the grammar picks the details.
enum class BuildingKind : u8 { House = 0, Apartments = 1, Civic = 2, Greenhouse = 3, Shed = 4 };
enum class RoofKind : u8 { Flat = 0, Gabled = 1, Hipped = 2, Spans = 3 };

/// The material slots of a building mesh. All but the window take their color from the vertex colors, which tint
/// the textured slots' near-white textures; uvs are in meters over `building_slot_meters` per texture repeat, laid
/// along each face's level direction and up its slope.
inline constexpr u32 building_matte_slot = 0;
inline constexpr u32 building_glass_slot = 1;
/// A facade pane, drawn as the room behind it (render/shader/window.py); its uv lays out that room's front wall.
inline constexpr u32 building_window_slot = 2;
inline constexpr u32 building_plaster_slot = 3;
inline constexpr u32 building_roof_slot = 4;
inline constexpr u32 building_stone_slot = 5;
inline constexpr u32 building_wood_slot = 6;
inline constexpr u32 building_slot_count = 7;
inline constexpr std::array<const char *, building_slot_count> building_slot_names{
    "matte", "glass", "window", "plaster", "roof", "stone", "wood"};
/// Meters each slot's texture covers before it repeats.
inline constexpr std::array<f64, building_slot_count> building_slot_meters{1.0, 1.0, 1.0, 4.0, 2.0, 2.0, 1.0};

/// What encloses a side of a house's lot.
enum class LotFence : u8 { None = 0, Picket = 1, Hedge = 2 };

/// The yard a house stands in, which the server keeps clear of other sites and the grammar dresses: fences, a gate
/// and a path of stepping stones from the front door, flower beds, a mailbox, bins and a garden tree.
struct BuildingLot {
    /// The lot's rectangle in the footprint's frame (x along the heading, y to its left).
    Eigen::Vector2d min = Eigen::Vector2d::Zero();
    Eigen::Vector2d max = Eigen::Vector2d::Zero();
    /// The side the front door faces, and every other side.
    LotFence front{LotFence::None};
    LotFence rest{LotFence::None};
    /// Bit i fences side i, counterclockwise from the side along min.y: min.y, max.x, max.y, min.x. The server clears
    /// a side a neighbouring lot already fences.
    u8 sides{};
};

struct BuildingShape {
    /// The footprint, counterclockwise seen from above, in meters along the site's heading (x) and to its left (y),
    /// around the site's position.
    std::vector<Eigen::Vector2d> ring;
    BuildingKind kind{BuildingKind::House};
    u32 levels{1};
    RoofKind roof{RoofKind::Flat};
    u64 seed{};
    /// The edge, from ring[front] to the next point, facing the street, which takes the entrance.
    Option<u32> front;
    /// A house's yard; none for other buildings and houses the server found no room around.
    Option<BuildingLot> lot;
    /// The ground's lowest and highest height under the footprint above the site's position, which the plinth spans.
    f64 ground_min{};
    f64 ground_max{};
};

/// A detail module of a house or its lot, modeled once and drawn instanced on every building that places it, where the
/// grammar grows only what follows the footprint. A module's name is the label an app's prop catalog gives its mesh.
enum class BuildingModule : u8 {
    Sill = 0,
    FlowerBoxRed = 1,
    FlowerBoxYellow = 2,
    FlowerBoxBlue = 3,
    Shutter = 4,
    Canopy = 5,
    Porch = 6,
    Downpipe = 7,
    DownpipeHead = 8,
    DownpipeShoe = 9,
    LotFence = 10,
    LotFencePost = 11,
    LotGate = 12,
    LotHedge = 13,
    LotShrub = 14,
    LotStone = 15,
    LotFlowerBedWarm = 16,
    LotFlowerBedCool = 17,
    LotMailbox = 18,
    LotBins = 19,
    LotTree = 20,
};
inline constexpr u32 building_module_count = 21;
/// The kit asset name of each module, in the enum's order.
inline constexpr std::array<const char *, building_module_count> building_module_names{"house_sill",
                                                                                       "house_flower_box_red",
                                                                                       "house_flower_box_yellow",
                                                                                       "house_flower_box_blue",
                                                                                       "house_shutter",
                                                                                       "house_canopy",
                                                                                       "house_porch",
                                                                                       "house_downpipe",
                                                                                       "house_downpipe_head",
                                                                                       "house_downpipe_shoe",
                                                                                       "lot_fence",
                                                                                       "lot_fence_post",
                                                                                       "lot_gate",
                                                                                       "lot_hedge",
                                                                                       "lot_shrub",
                                                                                       "lot_stone",
                                                                                       "lot_flower_bed_warm",
                                                                                       "lot_flower_bed_cool",
                                                                                       "lot_mailbox",
                                                                                       "lot_bins",
                                                                                       "lot_tree"};

/// A module placed on a building, in its mesh's site frame: the module's own x, y (up) and z (its front, out of the
/// wall) axes are the columns of `axes`, it is scaled by `scale` along them, and its pivot stands at `position`.
struct BuildingPart {
    BuildingModule module{};
    Eigen::Matrix3d axes = Eigen::Matrix3d::Identity();
    Eigen::Vector3d scale = Eigen::Vector3d::Ones();
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    /// The sRGB color of the module's "paint" node, the building's roof or accent; none keeps the module's own.
    Option<Eigen::Vector3f> tint;
    /// Set on a part standing on the lot's ground rather than on the building, which the grammar does not know: its
    /// position's height is then above the lowest ground the client samples at its pivot and `ground_reach` either way
    /// along its x axis, so a run of fence on a slope sinks at its high end rather than floats at its low one.
    Option<f64> ground_reach;
};

struct BuildingModel {
    geometry::SurfaceMesh mesh;
    std::vector<BuildingPart> parts;
};

/// The shape a building payload codes, its ground left level; why it is malformed otherwise.
Result<BuildingShape, std::string> decodeBuilding(std::string_view payload);

/// The building `shape` grows, in the frame site meshes stand in (planet_actor.cpp): +y up, +z along the heading and
/// +x to its left. Faces carry normals, flat but for rounded corners, uvs, colors and a building material slot; the
/// kit modules it places are in the same frame.
Result<BuildingModel, std::string> buildingModel(const BuildingShape &shape);

} // namespace pcg
} // namespace vernon

#endif

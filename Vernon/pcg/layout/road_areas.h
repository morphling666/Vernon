#ifndef VERNON_PROCEDUAL_GENERATOR_ROAD_AREAS_H
#define VERNON_PROCEDUAL_GENERATOR_ROAD_AREAS_H

#include "pcg/layout/planar_area.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <array>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace vernon {
namespace pcg {

/// \brief road_mesh.h's RoadLineKind codes. A line runs with the surface it bounds on its left; `RAISED` marks one
/// whose left surface is a sidewalk or island. Named apart from road_mesh.h's types: both are in `vernon`, and two
/// classes of one name break the one-definition rule silently.
struct RoadAreaLineKind {
    static constexpr i32 KERB = 0;
    static constexpr i32 EDGE = 1;
    static constexpr i32 DECK_EDGE = 2;
    static constexpr i32 ABUTMENT = 3;
    static constexpr i32 PIER = 4;
    static constexpr i32 DASHED = 5;
    static constexpr i32 DOUBLE = 6;
    static constexpr i32 RAISED = 0x10;
};

/// \brief road_profiles.py's RoadStyle and RoadMarking.
struct RoadStyle {
    static constexpr i32 MAJOR = 0;
    static constexpr i32 MINOR = 1;
    static constexpr i32 LANE = 2;
    static constexpr i32 SHARED = 3;
    static constexpr i32 COUNT = 4;
};
struct RoadMarking {
    static constexpr i32 NONE = 0;
    static constexpr i32 DASHED = 1;
    static constexpr i32 DOUBLE = 2;
};

struct RoadWay {
    /// \brief the resampled centre line, at least two points
    Polyline2 points;
    f64 half_width = 0.0;
    /// \brief the half width and a sidewalk where the way has one
    f64 reach = 0.0;
    bool sidewalk_left = false;
    bool sidewalk_right = false;
    i32 style = RoadStyle::MINOR;
    i32 marking = RoadMarking::NONE;
    /// \brief whether a bridge deck carries it
    bool span = false;
    /// \brief whether its deck passes over another road, drawn as a layer of its own
    bool elevated = false;
};

/// \brief a way leaving a junction: from point `index` of way `way` toward `step` (+1 or -1) along it, `reach` along
/// it to the next junction node or its end
struct RoadArm {
    usize way = 0;
    usize index = 0;
    i32 step = 1;
    Point2 direction{1.0, 0.0};
    f64 reach = 0.0;
};

struct RoadJunction {
    Point2 point{};
    std::vector<RoadArm> arms;
};

/// \brief the median between the paired carriageways `a` and `b`
struct RoadMedian {
    usize a = 0;
    usize b = 0;
    std::vector<PlanarArea> strips;
};

struct RoadAreaLine {
    i32 kind = RoadAreaLineKind::EDGE;
    Polyline2 points;
    /// \brief how far along its way a marking starts, so dashes run on across pieces
    f64 along = 0.0;
};

/// \brief the surfaces of one layer of ways, in the network's meters
struct RoadLayer {
    /// \brief the carriageway per style, in the order the styles took their shares; together they tile it
    std::vector<std::pair<i32, PlanarArea>> styles;
    PlanarArea carriageway;
    PlanarArea sidewalks;
    PlanarArea paved_islands;
    PlanarArea green_islands;
    PlanarArea decks;
    PlanarArea crossings;
    /// \brief the carriageway, sidewalks and paved islands together
    PlanarArea surface;
    std::vector<RoadAreaLine> lines;
    /// \brief the network's ways the layer draws
    std::vector<usize> ways;
};

/// \brief the ground's layer and, where decks pass over roads, the decks' layer, which meets the ground's at its
/// abutments and may overlap it seen from above
struct RoadAreas {
    RoadLayer ground;
    Option<RoadLayer> elevated;
};

/// \brief A road network's areas: the carriageway, the union of every way's outline closed by the kerb fillet radius
/// so each concave corner rounds, and the sidewalks, islands, crossings, decks and lines cut from it. Immutable once
/// built, so windows are built on threads of their own.
class RoadPlan {
public:
    /// \brief areas within a window depend only on the ways this near it: kerb fillets, sidewalks, deck joints and
    /// crossings reach a few meters, medians pair carriageways at most 30 m apart, an island is under 400 m2
    static constexpr f64 WINDOW_MARGIN_M = 40.0;

    static Result<RoadPlan, std::string> of(std::vector<RoadWay> ways, std::vector<RoadJunction> junctions,
                                            std::vector<RoadMedian> medians);

    /// \brief the whole network's areas
    [[nodiscard]] RoadAreas areas() const;
    /// \brief per window (lo, hi), the areas inside it as the whole network's, built from the ways within
    /// `WINDOW_MARGIN_M` of it, the windows on several threads
    [[nodiscard]] std::vector<RoadAreas> areas(const std::vector<std::array<Point2, 2>> &windows) const;

    [[nodiscard]] const std::vector<RoadWay> &ways() const { return ways_; }

private:
    using Key = std::pair<i64, i64>;

    struct Zone {
        Point2 point{};
        /// \brief how far the junction's mouths reach from its node
        f64 radius = 0.0;
    };

    RoadPlan() = default;

    [[nodiscard]] RoadAreas build(const std::vector<usize> &near) const;
    [[nodiscard]] RoadLayer layer(const std::vector<usize> &chosen, const PlanarArea *joins, const PlanarArea *avoid,
                                  const std::set<Key> &caps, const PlanarArea *cut) const;
    [[nodiscard]] f64 mouth(const RoadJunction &junction, usize k) const;
    [[nodiscard]] PlanarArea crossings(const std::vector<usize> &chosen, const PlanarArea &carriageway,
                                       const PlanarArea &sidewalks, const PlanarArea &islands) const;
    [[nodiscard]] std::vector<RoadAreaLine> markings(const std::vector<usize> &chosen,
                                                     const PlanarArea &carriageway) const;
    [[nodiscard]] std::vector<RoadAreaLine> piers(const std::vector<usize> &chosen, const PlanarArea &decks,
                                                  const PlanarArea *avoid) const;
    [[nodiscard]] bool acrossMedian(const RoadJunction &junction, const RoadArm &arm, Point2 end) const;

    std::vector<RoadWay> ways_;
    /// \brief per way, its centre line simplified, ends kept: what its areas are drawn from
    std::vector<Polyline2> plans_;
    /// \brief per way, (x0, y0, x1, y1) of its points
    std::vector<std::array<f64, 4>> bounds_;
    std::vector<RoadJunction> junctions_;
    std::vector<RoadMedian> medians_;
    /// \brief the paired ways, (lower, higher)
    std::set<std::pair<usize, usize>> pairs_;
    /// \brief per junction, in order
    std::vector<Zone> zones_;
    /// \brief by node key, the zone radius and the junction there; the last junction at a key wins
    std::map<Key, f64> zone_radius_;
    std::map<Key, usize> junction_at_;
};

} // namespace pcg
} // namespace vernon

#endif // VERNON_PROCEDUAL_GENERATOR_ROAD_AREAS_H

#include "road_areas.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <iterator>
#include <limits>
#include <thread>

// The areas must not depend on the compiler, so a product is fused into a sum only where `dot` asks for it.
#if defined(__clang__)
#pragma clang fp contract(off)
#elif defined(_MSC_VER)
#pragma fp_contract(off)
#endif

namespace vernon {
namespace pcg {

namespace {

using Key = std::pair<i64, i64>;

// OSM nodes are matched by their local position to the centimeter.
constexpr f64 NODE_SNAP = 100.0;
constexpr f64 SIDEWALK_M = 2.0;
// Kerb corners round at this radius.
constexpr f64 FILLET_M = 3.0;
// Enclosed holes smaller than this are traffic islands rather than blocks.
constexpr f64 ISLAND_AREA_M2 = 400.0;
// Islands narrower than this are paved on top; wider ones are grass.
constexpr f64 PAVED_ISLAND_M = 4.0;
// Island ends round at most this much.
constexpr f64 NOSE_M = 0.8;
// Zebra crossings: bars this wide every period across the mouth, this long along the arm, starting this far past
// the junction's mouth.
constexpr f64 BAR_M = 0.5;
constexpr f64 BAR_PERIOD_M = 1.0;
constexpr f64 CROSSING_LENGTH_M = 3.0;
constexpr f64 CROSSING_GAP_M = 0.3;
// A crossing's corners stand on a sidewalk or a refuge island this close.
constexpr f64 CORNER_REACH_M = 1.2;
// Bridges carry a pier every this far along spans at least this long.
constexpr f64 PIER_SPACING_M = 15.0;
constexpr f64 PIER_SPAN_M = 18.0;
constexpr f64 EDGE_EPS = 0.05;
constexpr f64 SLIVER_M2 = 0.01;
constexpr f64 SPIKE_M = 0.01;
// An abutment has ground this far outside its deck.
constexpr f64 ABUT_PROBE_M = 0.1;
// Ways are resampled every 2 m for their lifts, nearly all of it straight; areas are drawn from them simplified to
// this. Unsimplified, every union and difference ran over some 100k vertices a partition.
constexpr f64 PLAN_TOLERANCE_M = 0.02;

Key keyOf(Point2 p) {
    return {static_cast<i64>(std::nearbyint(p[0] * NODE_SNAP)), static_cast<i64>(std::nearbyint(p[1] * NODE_SNAP))};
}

Point2 add(Point2 a, Point2 b) { return {a[0] + b[0], a[1] + b[1]}; }
Point2 sub(Point2 a, Point2 b) { return {a[0] - b[0], a[1] - b[1]}; }
Point2 scaled(Point2 v, f64 s) { return {v[0] * s, v[1] * s}; }
Point2 midpoint(Point2 a, Point2 b) { return {0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])}; }
Point2 leftNormal(Point2 d) { return {-d[1], d[0]}; }

/// The dot product as numpy's two-element dot rounds it, the second product fused into the first.
f64 dot(Point2 a, Point2 b) { return std::fma(a[1], b[1], a[0] * b[0]); }
f64 norm(Point2 v) { return std::sqrt(dot(v, v)); }
/// A segment's length along a polyline, unfused.
f64 stepLength(Point2 a, Point2 b) {
    const Point2 d = sub(b, a);
    return std::sqrt(d[0] * d[0] + d[1] * d[1]);
}

Point2 unitOf(Point2 v) {
    const f64 n = norm(v);
    return n > 1e-12 ? Point2{v[0] / n, v[1] / n} : Point2{1.0, 0.0};
}

/// Python's float floor division.
f64 floorDiv(f64 a, f64 b) {
    const f64 mod = std::fmod(a, b);
    f64 div = (a - mod) / b;
    if (mod != 0.0 && ((b < 0.0) != (mod < 0.0))) {
        div -= 1.0;
    }
    f64 out = std::floor(div);
    if (div - out > 0.5) {
        out += 1.0;
    }
    return out;
}

std::vector<f64> arcOf(const Polyline2 &line) {
    std::vector<f64> arc(line.size(), 0.0);
    for (usize k = 1; k < line.size(); ++k) {
        arc[k] = arc[k - 1] + stepLength(line[k - 1], line[k]);
    }
    return arc;
}

/// The point `s` along `line` (at least two points), clamped to its ends.
Point2 interpolate(const Polyline2 &line, const std::vector<f64> &arc, f64 s) {
    const f64 at = std::min(std::max(s, 0.0), arc.back());
    const i64 found = static_cast<i64>(std::upper_bound(arc.begin(), arc.end(), at) - arc.begin()) - 1;
    const usize k = static_cast<usize>(std::clamp<i64>(found, 0, static_cast<i64>(arc.size()) - 2));
    const f64 step = arc[k + 1] - arc[k];
    const f64 t = step > 0.0 ? (at - arc[k]) / std::max(step, 1e-300) : 0.0;
    return {line[k][0] + t * (line[k + 1][0] - line[k][0]), line[k][1] + t * (line[k + 1][1] - line[k][1])};
}

/// How far along `line` the point nearest `query` lies, the first segment's where several are as near.
f64 locate(const Polyline2 &line, Point2 query) {
    const std::vector<f64> arc = arcOf(line);
    f64 best = std::numeric_limits<f64>::infinity();
    f64 out = 0.0;
    for (usize k = 0; k + 1 < line.size(); ++k) {
        const Point2 d = sub(line[k + 1], line[k]);
        const f64 length2 = d[0] * d[0] + d[1] * d[1];
        const Point2 q = sub(query, line[k]);
        const f64 t = std::clamp((q[0] * d[0] + q[1] * d[1]) / std::max(length2, 1e-300), 0.0, 1.0);
        const Point2 gap{q[0] - t * d[0], q[1] - t * d[1]};
        const f64 g = gap[0] * gap[0] + gap[1] * gap[1];
        if (g < best) {
            best = g;
            out = arc[k] + t * std::sqrt(length2);
        }
    }
    return out;
}

/// The point `s` from point `index` of `way` toward `step`, and the way's direction there toward `step`.
std::pair<Point2, Point2> along(const RoadWay &way, usize index, i32 step, f64 s) {
    Polyline2 line;
    if (step > 0) {
        line.assign(way.points.begin() + static_cast<i64>(index), way.points.end());
    } else {
        line.assign(way.points.rbegin() + static_cast<i64>(way.points.size() - 1 - index), way.points.rend());
    }
    const bool flat = std::all_of(line.begin(), line.end(), [&](const Point2 &p) { return p == line.front(); });
    if (line.size() < 2 || flat) {
        return {line.front(), {1.0, 0.0}};
    }
    const std::vector<f64> arc = arcOf(line);
    const Point2 p = interpolate(line, arc, s);
    const Point2 d = sub(interpolate(line, arc, s + 0.5), interpolate(line, arc, s - 0.5));
    const f64 n = std::max(norm(d), 1e-12);
    return {p, {d[0] / n, d[1] / n}};
}

PlanarArea unionOf(const std::vector<PlanarArea> &areas) {
    std::vector<const PlanarArea *> all;
    all.reserve(areas.size());
    for (const PlanarArea &area : areas) {
        all.push_back(&area);
    }
    return PlanarArea::unionAll(all);
}

PlanarArea unionOf(std::initializer_list<const PlanarArea *> areas) { return PlanarArea::unionAll(areas); }

/// A way's carriageway: flat across a dead end, round where it meets another way, so ways meeting at an angle leave
/// no notch.
PlanarArea outline(const RoadWay &way, const Polyline2 &plan, bool internal_start, bool internal_end) {
    std::vector<PlanarArea> parts{PlanarArea::strip(plan, way.half_width, LineCap::Flat)};
    if (internal_start) {
        parts.push_back(PlanarArea::disc(way.points.front(), way.half_width));
    }
    if (internal_end) {
        parts.push_back(PlanarArea::disc(way.points.back(), way.half_width));
    }
    return unionOf(parts);
}

/// The side of a way's `plan` out to `reach`, run on past its ends by `run_start` and `run_end`.
PlanarArea sideMask(const Polyline2 &plan, bool left, f64 reach, f64 run_start, f64 run_end) {
    Polyline2 points = plan;
    if ((run_start > 0.0 || run_end > 0.0) && plan.size() >= 2) {
        const Point2 head = scaled(unitOf(sub(plan[0], plan[1])), run_start);
        const Point2 tail = scaled(unitOf(sub(plan.back(), plan[plan.size() - 2])), run_end);
        points.insert(points.begin(), add(plan.front(), head));
        points.push_back(add(plan.back(), tail));
    }
    if (!left) {
        std::reverse(points.begin(), points.end());
    }
    return PlanarArea::leftSide(points, reach);
}

/// `coords` running with `left_of` on its left, or none when neither side is.
Option<Polyline2> oriented(const Polyline2 &coords, const PlanarArea &left_of) {
    constexpr f64 eps = 0.1;
    if (coords.size() < 2) {
        return none;
    }
    for (usize k = 0; k + 1 < coords.size(); ++k) {
        const Point2 a = coords[k];
        const Point2 b = coords[k + 1];
        const Point2 d = sub(b, a);
        const f64 n = norm(d);
        if (!(n > 0.2)) {
            continue;
        }
        const Point2 across = scaled(leftNormal({d[0] / n, d[1] / n}), eps);
        const Point2 middle = midpoint(a, b);
        if (left_of.contains(add(middle, across))) {
            return coords;
        }
        if (left_of.contains(sub(middle, across))) {
            return Polyline2(coords.rbegin(), coords.rend());
        }
        return none;
    }
    return none;
}

std::vector<Polyline2> merged(const PlanarLines &lines) { return lines.merged().lines(); }

/// The [first, last) index runs where `mask` holds.
std::vector<std::pair<usize, usize>> runs(const std::vector<bool> &mask) {
    std::vector<std::pair<usize, usize>> out;
    for (usize k = 0; k < mask.size(); ++k) {
        if (mask[k] && (k == 0 || !mask[k - 1])) {
            out.emplace_back(k, k);
        }
        if (mask[k]) {
            out.back().second = k + 1;
        }
    }
    return out;
}

/// Kerbs where raised surfaces meet the carriageway, edges where the road meets the ground, and on decks their
/// railings and abutments: where they meet the layer's ground surface, or `joins` for a layer of decks only.
std::vector<RoadAreaLine> edgeLines(const RoadLayer &layer, const PlanarArea *joins) {
    const PlanarArea raised = unionOf({&layer.sidewalks, &layer.paved_islands});
    const PlanarArea &decks = layer.decks;
    std::vector<RoadAreaLine> lines;
    const auto add_lines = [&](i32 kind, const std::vector<Polyline2> &pieces, const PlanarArea &left_of,
                               const PlanarArea *raised_test) {
        for (const Polyline2 &piece : pieces) {
            Option<Polyline2> found = oriented(piece, left_of);
            if (!found.has_value()) {
                continue;
            }
            Polyline2 coords = std::move(found).unwrap();
            i32 k = kind;
            if (raised_test != nullptr) {
                const Point2 d = unitOf(sub(coords[1], coords[0]));
                const Point2 probe = add(midpoint(coords[0], coords[1]), scaled(leftNormal(d), 0.1));
                if (raised_test->contains(probe)) {
                    k |= RoadAreaLineKind::RAISED;
                }
            }
            lines.push_back({k, std::move(coords), 0.0});
        }
    };

    const PlanarArea deck_near = decks.buffered(EDGE_EPS, AreaJoin::Round);
    const PlanarArea cw_near = layer.carriageway.buffered(EDGE_EPS, AreaJoin::Round);
    if (!raised.empty()) {
        const PlanarLines boundary = raised.boundary();
        add_lines(RoadAreaLineKind::KERB | RoadAreaLineKind::RAISED, merged(boundary.inside(cw_near)), raised, nullptr);
        add_lines(RoadAreaLineKind::EDGE | RoadAreaLineKind::RAISED,
                  merged(boundary.outside(cw_near).outside(deck_near)), raised, nullptr);
    }
    const PlanarArea &green = layer.green_islands;
    if (!green.empty()) {
        add_lines(RoadAreaLineKind::KERB | RoadAreaLineKind::RAISED, merged(green.boundary().inside(cw_near)), green,
                  nullptr);
    }
    const PlanarLines open_edge = layer.carriageway.boundary()
                                      .outside(raised.buffered(EDGE_EPS, AreaJoin::Round))
                                      .outside(green.buffered(EDGE_EPS, AreaJoin::Round))
                                      .outside(deck_near);
    add_lines(RoadAreaLineKind::EDGE, merged(open_edge), layer.carriageway, nullptr);
    if (decks.empty()) {
        return lines;
    }
    const PlanarArea ground = joins != nullptr ? *joins : layer.surface.subtract(decks);
    const PlanarArea ground_near = ground.buffered(EDGE_EPS, AreaJoin::Round);
    const PlanarLines boundary = decks.boundary();
    add_lines(RoadAreaLineKind::DECK_EDGE, merged(boundary.outside(ground_near)), decks, &raised);
    // Where a deck's side and the surface's edge coincide, the ground left beside it can be a spike of no width
    // along the whole side; only stretches with ground just outside them are abutments.
    for (const Polyline2 &line : merged(boundary.inside(ground_near))) {
        Option<Polyline2> found = oriented(line, decks);
        if (!found.has_value()) {
            continue;
        }
        const Polyline2 coords = std::move(found).unwrap();
        std::vector<bool> on(coords.size() - 1);
        for (usize k = 0; k + 1 < coords.size(); ++k) {
            const Point2 d = sub(coords[k + 1], coords[k]);
            const f64 n = std::max(stepLength(coords[k], coords[k + 1]), 1e-12);
            const Point2 out{d[1] / n, -d[0] / n};
            on[k] = ground.contains(add(midpoint(coords[k + 1], coords[k]), scaled(out, ABUT_PROBE_M)));
        }
        for (const i32 kind : {RoadAreaLineKind::ABUTMENT, RoadAreaLineKind::DECK_EDGE}) {
            std::vector<bool> mine(on.size());
            for (usize k = 0; k < on.size(); ++k) {
                mine[k] = kind == RoadAreaLineKind::ABUTMENT ? on[k] : !on[k];
            }
            std::vector<Polyline2> pieces;
            for (const auto &[a, b] : runs(mine)) {
                pieces.emplace_back(coords.begin() + static_cast<i64>(a), coords.begin() + static_cast<i64>(b) + 1);
            }
            add_lines(kind, pieces, decks, &raised);
        }
    }
    return lines;
}

} // namespace

Result<RoadPlan, std::string> RoadPlan::of(std::vector<RoadWay> ways, std::vector<RoadJunction> junctions,
                                           std::vector<RoadMedian> medians) {
    for (const RoadWay &way : ways) {
        if (way.points.size() < 2) {
            return Err(std::string("a way has fewer than two points"));
        }
    }
    for (const RoadJunction &junction : junctions) {
        if (junction.arms.empty()) {
            return Err(std::string("a junction has no arms"));
        }
        for (const RoadArm &arm : junction.arms) {
            if (arm.way >= ways.size() || arm.index >= ways[arm.way].points.size() ||
                (arm.step != 1 && arm.step != -1)) {
                return Err(std::string("an arm leaves no point of its way"));
            }
        }
    }
    for (const RoadMedian &median : medians) {
        if (median.a >= ways.size() || median.b >= ways.size() || median.a == median.b) {
            return Err(std::string("a median pairs no two ways"));
        }
    }
    RoadPlan plan;
    for (const RoadWay &way : ways) {
        plan.plans_.push_back(simplifyLine(way.points, PLAN_TOLERANCE_M));
        std::array<f64, 4> box{way.points[0][0], way.points[0][1], way.points[0][0], way.points[0][1]};
        for (const Point2 &p : way.points) {
            box = {std::min(box[0], p[0]), std::min(box[1], p[1]), std::max(box[2], p[0]), std::max(box[3], p[1])};
        }
        plan.bounds_.push_back(box);
    }
    plan.ways_ = std::move(ways);
    plan.junctions_ = std::move(junctions);
    for (const RoadMedian &median : medians) {
        plan.pairs_.emplace(std::min(median.a, median.b), std::max(median.a, median.b));
    }
    plan.medians_ = std::move(medians);
    for (usize j = 0; j < plan.junctions_.size(); ++j) {
        const RoadJunction &junction = plan.junctions_[j];
        f64 radius = plan.mouth(junction, 0);
        for (usize k = 1; k < junction.arms.size(); ++k) {
            radius = std::max(radius, plan.mouth(junction, k));
        }
        radius += 0.5;
        plan.zones_.push_back({junction.point, radius});
        plan.zone_radius_[keyOf(junction.point)] = radius;
        plan.junction_at_[keyOf(junction.point)] = j;
    }
    return Ok(std::move(plan));
}

RoadAreas RoadPlan::areas() const {
    std::vector<usize> near(ways_.size());
    for (usize i = 0; i < near.size(); ++i) {
        near[i] = i;
    }
    return build(near);
}

std::vector<RoadAreas> RoadPlan::areas(const std::vector<std::array<Point2, 2>> &windows) const {
    std::vector<RoadAreas> out(windows.size());
    std::atomic<usize> next{0};
    const auto work = [&] {
        for (usize w = next.fetch_add(1); w < windows.size(); w = next.fetch_add(1)) {
            const Point2 lo = sub(windows[w][0], {WINDOW_MARGIN_M, WINDOW_MARGIN_M});
            const Point2 hi = add(windows[w][1], {WINDOW_MARGIN_M, WINDOW_MARGIN_M});
            std::vector<usize> near;
            for (usize i = 0; i < ways_.size(); ++i) {
                const std::array<f64, 4> &b = bounds_[i];
                if (b[2] >= lo[0] && b[3] >= lo[1] && b[0] <= hi[0] && b[1] <= hi[1]) {
                    near.push_back(i);
                }
            }
            out[w] = build(near);
        }
    };
    const usize threads = std::min<usize>(windows.size(), std::max(1U, std::thread::hardware_concurrency()));
    std::vector<std::thread> pool;
    for (usize t = 1; t < threads; ++t) {
        pool.emplace_back(work);
    }
    work();
    for (std::thread &thread : pool) {
        thread.join();
    }
    return out;
}

RoadAreas RoadPlan::build(const std::vector<usize> &near) const {
    std::vector<usize> elevated;
    std::vector<usize> ground;
    for (const usize i : near) {
        (ways_[i].elevated ? elevated : ground).push_back(i);
    }
    RoadAreas areas{layer(ground, nullptr, nullptr, {}, nullptr), none};
    if (elevated.empty()) {
        return areas;
    }
    constexpr f64 reach = SIDEWALK_M + 0.05;
    // The ground ways a deck runs on from carry it at its ends.
    std::set<Key> ends;
    for (const usize i : elevated) {
        ends.insert(keyOf(ways_[i].points.front()));
        ends.insert(keyOf(ways_[i].points.back()));
    }
    std::vector<usize> joined;
    for (const usize i : ground) {
        if (ends.count(keyOf(ways_[i].points.front())) != 0 || ends.count(keyOf(ways_[i].points.back())) != 0) {
            joined.push_back(i);
        }
    }
    std::vector<PlanarArea> join_strips;
    for (const usize i : joined) {
        join_strips.push_back(PlanarArea::strip(plans_[i], ways_[i].half_width + reach, LineCap::Round));
    }
    const PlanarArea joins = unionOf(join_strips);
    // Each layer ends square to its own way, so where the road bends at a joint the two ends leave a wedge between
    // them. The deck runs on round past its end and gives up what the ramp covers there, so the layers share one
    // boundary. Only near the joint: a street passing under the deck keeps its deck over it, even close to the joint.
    std::set<Key> nodes;
    f64 width = 0.0;
    for (usize n = 0; n < joined.size(); ++n) {
        const RoadWay &way = ways_[joined[n]];
        for (const Key k : {keyOf(way.points.front()), keyOf(way.points.back())}) {
            if (ends.count(k) != 0) {
                nodes.insert(k);
            }
        }
        width = n == 0 ? way.reach : std::max(width, way.reach);
    }
    std::vector<PlanarArea> discs;
    for (const Key &k : nodes) {
        discs.push_back(PlanarArea::disc(
            {static_cast<f64>(k.first) / NODE_SNAP, static_cast<f64>(k.second) / NODE_SNAP}, width + 2.0));
    }
    const PlanarArea cut = areas.ground.surface.intersect(joins).intersect(unionOf(discs));
    const PlanarArea avoid = unionOf({&areas.ground.carriageway, &areas.ground.sidewalks});
    RoadLayer decks = layer(elevated, &joins, &avoid, nodes, &cut);
    // Where a ramp runs on onto a deck the road goes on: its end is no edge, and a wall there would stand across the
    // road down to the ground below.
    const PlanarArea deck = unionOf({&decks.carriageway, &decks.sidewalks}).buffered(EDGE_EPS * 2.0, AreaJoin::Round);
    std::vector<RoadAreaLine> kept;
    for (RoadAreaLine &line : areas.ground.lines) {
        if ((line.kind & ~RoadAreaLineKind::RAISED) != RoadAreaLineKind::EDGE) {
            kept.push_back(std::move(line));
            continue;
        }
        for (Polyline2 &piece : merged(PlanarLines::of({line.points}).outside(deck))) {
            kept.push_back({line.kind, std::move(piece), 0.0});
        }
    }
    areas.ground.lines = std::move(kept);
    areas.elevated = std::move(decks);
    return areas;
}

RoadLayer RoadPlan::layer(const std::vector<usize> &chosen, const PlanarArea *joins, const PlanarArea *avoid,
                          const std::set<Key> &caps, const PlanarArea *cut) const {
    RoadLayer out;
    out.ways = chosen;
    if (chosen.empty()) {
        return out;
    }
    std::map<Key, i32> ends;
    std::set<Key> interior;
    for (const usize i : chosen) {
        const Polyline2 &points = ways_[i].points;
        ++ends[keyOf(points.front())];
        ++ends[keyOf(points.back())];
        for (usize k = 1; k + 1 < points.size(); ++k) {
            interior.insert(keyOf(points[k]));
        }
    }
    const auto internal = [&](Point2 p) {
        const Key k = keyOf(p);
        const auto found = ends.find(k);
        return (found != ends.end() && found->second >= 2) || interior.count(k) != 0 || caps.count(k) != 0;
    };

    std::vector<PlanarArea> outlines;
    for (const usize i : chosen) {
        const RoadWay &way = ways_[i];
        outlines.push_back(outline(way, plans_[i], internal(way.points.front()), internal(way.points.back())));
    }
    const PlanarArea all = unionOf(outlines);
    PlanarArea closed = all.buffered(FILLET_M, AreaJoin::Round).buffered(-FILLET_M, AreaJoin::Round).unite(all);
    if (cut != nullptr) {
        closed = closed.subtract(*cut);
    }

    // Medians stop where another road crosses them, their ends rounded; a layer draws only its own pairs'.
    const std::set<usize> mine(chosen.begin(), chosen.end());
    std::vector<const PlanarArea *> strips;
    for (const RoadMedian &median : medians_) {
        if (mine.count(median.a) != 0 && mine.count(median.b) != 0) {
            for (const PlanarArea &strip : median.strips) {
                strips.push_back(&strip);
            }
        }
    }
    PlanarArea medians = PlanarArea::unionAll(strips)
                             .subtract(all)
                             .buffered(-NOSE_M * 0.5, AreaJoin::Round)
                             .buffered(NOSE_M * 0.5, AreaJoin::Round);
    std::vector<PlanarArea> span_strips;
    for (const usize i : chosen) {
        const RoadWay &way = ways_[i];
        if (way.span || way.elevated) {
            span_strips.push_back(PlanarArea::strip(plans_[i], way.half_width + SIDEWALK_M + 0.05, LineCap::Flat));
        }
    }
    const PlanarArea deck_mask = unionOf(span_strips);
    medians = medians.subtract(deck_mask);

    PlanarArea carriageway = closed.subtract(medians);
    std::vector<PlanarArea> island_parts{medians};
    for (PlanarArea &hole : carriageway.holes()) {
        if (hole.area() < ISLAND_AREA_M2) {
            island_parts.push_back(std::move(hole));
        }
    }
    const PlanarArea islands = unionOf(island_parts);
    carriageway = carriageway.subtract(islands);

    std::vector<PlanarArea> paved;
    std::vector<PlanarArea> green;
    for (PlanarArea &island : islands.parts()) {
        const f64 width = 2.0 * island.area() / std::max(island.perimeter(), 1e-9);
        (width < PAVED_ISLAND_M ? paved : green).push_back(std::move(island));
    }
    out.paved_islands = unionOf(paved);
    out.green_islands = unionOf(green);

    // Where two ways of the layer run on into each other, each one's side ends square to it, which leaves a wedge
    // unpaved outside a bend there. Their sides run on into each other, where both have that side.
    std::map<Key, std::vector<std::pair<usize, bool>>> chained;
    for (usize w = 0; w < chosen.size(); ++w) {
        const Polyline2 &points = ways_[chosen[w]].points;
        for (const auto &[p, start] : {std::pair{points.front(), true}, std::pair{points.back(), false}}) {
            const Key k = keyOf(p);
            if (ends[k] == 2 && interior.count(k) == 0) {
                chained[k].emplace_back(w, start);
            }
        }
    }
    const auto run_on = [&](usize w, bool start, bool left) {
        const RoadWay &way = ways_[chosen[w]];
        const Key k = keyOf(start ? way.points.front() : way.points.back());
        if (caps.count(k) != 0) {
            return way.reach + 1.0;
        }
        const auto found = chained.find(k);
        if (found == chained.end()) {
            return 0.0;
        }
        const auto other = std::find_if(found->second.begin(), found->second.end(),
                                        [&](const auto &t) { return t != std::pair{w, start}; });
        // Running on the same way, the other's side is this one's.
        const bool same = start != other->second ? left : !left;
        const RoadWay &next = ways_[chosen[other->first]];
        return (same ? next.sidewalk_left : next.sidewalk_right) ? way.reach : 0.0;
    };
    std::vector<PlanarArea> masks;
    for (usize w = 0; w < chosen.size(); ++w) {
        const RoadWay &way = ways_[chosen[w]];
        for (const auto &[left, has] : {std::pair{true, way.sidewalk_left}, std::pair{false, way.sidewalk_right}}) {
            if (has) {
                masks.push_back(sideMask(plans_[chosen[w]], left, way.half_width + SIDEWALK_M + FILLET_M + 1.0,
                                         run_on(w, true, left), run_on(w, false, left)));
            }
        }
    }
    if (!masks.empty()) {
        const PlanarArea band = carriageway.buffered(SIDEWALK_M, AreaJoin::Round).subtract(carriageway);
        PlanarArea sidewalks = band.intersect(unionOf(masks)).subtract(islands);
        if (cut != nullptr) {
            sidewalks = sidewalks.subtract(*cut);
        }
        out.sidewalks = sidewalks.buffered(-0.05, AreaJoin::Round).buffered(0.05, AreaJoin::Round);
    }

    // A style's share of the carriageway is what its ways reach, the major ways first, so a junction takes its
    // major road's surface.
    PlanarArea left = carriageway;
    for (i32 style = 0; style < RoadStyle::COUNT; ++style) {
        std::vector<const PlanarArea *> reached;
        for (usize w = 0; w < chosen.size(); ++w) {
            if (ways_[chosen[w]].style == style) {
                reached.push_back(&outlines[w]);
            }
        }
        if (reached.empty() || left.empty()) {
            continue;
        }
        const PlanarArea reach = PlanarArea::unionAll(reached).buffered(FILLET_M + 0.5, AreaJoin::Round);
        PlanarArea share = left.intersect(reach);
        left = left.subtract(reach);
        if (!share.empty()) {
            out.styles.emplace_back(style, std::move(share));
        }
    }
    if (!left.empty()) {
        const auto minor = std::find_if(out.styles.begin(), out.styles.end(),
                                        [](const auto &s) { return s.first == RoadStyle::MINOR; });
        if (minor == out.styles.end()) {
            out.styles.emplace_back(RoadStyle::MINOR, left);
        } else {
            minor->second = left.unite(minor->second);
        }
    }

    // The sidewalks and the carriageway they are cut from meet only to rounding, which leaves slivers between them
    // that would draw as edges.
    out.surface = unionOf({&carriageway, &out.sidewalks, &out.paved_islands}).filled(SLIVER_M2);
    if (joins != nullptr) {
        out.decks = out.surface;
    } else {
        // Where the mask's and the surface's edges coincide, as at a span's flat end, the cut leaves parts and
        // spikes of no width, which would draw as railings; a mitred opening drops them, corners kept.
        out.decks = out.surface.intersect(deck_mask)
                        .buffered(-SPIKE_M, AreaJoin::Mitre)
                        .buffered(SPIKE_M, AreaJoin::Mitre)
                        .withoutParts(SLIVER_M2);
    }
    out.crossings = crossings(chosen, carriageway, out.sidewalks, islands);
    out.carriageway = std::move(carriageway);
    out.lines = edgeLines(out, joins);
    std::vector<RoadAreaLine> centre = markings(chosen, out.carriageway);
    std::vector<RoadAreaLine> standing = piers(chosen, out.decks, avoid);
    out.lines.insert(out.lines.end(), std::make_move_iterator(centre.begin()), std::make_move_iterator(centre.end()));
    out.lines.insert(out.lines.end(), std::make_move_iterator(standing.begin()),
                     std::make_move_iterator(standing.end()));
    return out;
}

f64 RoadPlan::mouth(const RoadJunction &junction, usize k) const {
    const RoadArm &arm = junction.arms[k];
    const f64 w = ways_[arm.way].half_width;
    f64 need = 0.0;
    for (usize j = 0; j < junction.arms.size(); ++j) {
        if (j == k) {
            continue;
        }
        const RoadArm &other = junction.arms[j];
        const f64 cos = dot(arm.direction, other.direction);
        const f64 sin = std::sqrt(std::max(1.0 - cos * cos, 0.0));
        if (cos < -0.94) {
            continue;
        }
        const f64 wo = ways_[other.way].half_width;
        need = std::max(need, (wo + w * std::abs(cos)) / std::max(sin, 0.25) + FILLET_M);
    }
    return std::min(need, 25.0);
}

bool RoadPlan::acrossMedian(const RoadJunction &junction, const RoadArm &arm, Point2 end) const {
    const auto found = junction_at_.find(keyOf(end));
    if (found == junction_at_.end()) {
        return false;
    }
    const RoadJunction &other = junctions_[found->second];
    for (const RoadArm &here : junction.arms) {
        for (const RoadArm &there : other.arms) {
            if (here.way != arm.way && there.way != arm.way && here.way != there.way &&
                pairs_.count({std::min(here.way, there.way), std::max(here.way, there.way)}) != 0) {
                return true;
            }
        }
    }
    return false;
}

PlanarArea RoadPlan::crossings(const std::vector<usize> &chosen, const PlanarArea &carriageway,
                               const PlanarArea &sidewalks, const PlanarArea &islands) const {
    const PlanarArea refuge = unionOf({&sidewalks, &islands});
    const std::set<usize> mine(chosen.begin(), chosen.end());
    std::vector<Polyline2> bars;
    for (const RoadJunction &junction : junctions_) {
        const bool all_mine = std::all_of(junction.arms.begin(), junction.arms.end(),
                                          [&](const RoadArm &a) { return mine.count(a.way) != 0; });
        const bool major = std::any_of(junction.arms.begin(), junction.arms.end(),
                                       [&](const RoadArm &a) { return ways_[a.way].style == RoadStyle::MAJOR; });
        if (!all_mine || !major) {
            continue;
        }
        for (usize k = 0; k < junction.arms.size(); ++k) {
            const RoadArm &arm = junction.arms[k];
            const RoadWay &way = ways_[arm.way];
            if (way.style != RoadStyle::MAJOR && way.style != RoadStyle::MINOR) {
                continue;
            }
            const f64 start = mouth(junction, k) + CROSSING_GAP_M;
            // A junction complex is crossed at its outer mouths only: an arm must hold the crossing clear of the
            // next junction's mouths too, and one through a dual carriageway's median gap holds none however wide.
            const Point2 end = along(way, arm.index, arm.step, arm.reach).first;
            const auto ahead = zone_radius_.find(keyOf(end));
            if (arm.reach < start + CROSSING_LENGTH_M + 1.0 + (ahead == zone_radius_.end() ? 0.0 : ahead->second) ||
                acrossMedian(junction, arm, end)) {
                continue;
            }
            const auto [p0, d0] = along(way, arm.index, arm.step, start);
            const Point2 p1 = along(way, arm.index, arm.step, start + CROSSING_LENGTH_M).first;
            const Point2 n = leftNormal(d0);
            const f64 w = way.half_width;
            const Point2 corner_left = add(p0, scaled(n, w + 0.5));
            const Point2 corner_right = sub(p0, scaled(n, w + 0.5));
            if (!(refuge.distance(corner_left) < CORNER_REACH_M) || !(refuge.distance(corner_right) < CORNER_REACH_M)) {
                continue;
            }
            const i64 count = static_cast<i64>(std::floor((2.0 * w - BAR_M) / BAR_PERIOD_M)) + 1;
            const f64 first = -0.5 * static_cast<f64>(count - 1) * BAR_PERIOD_M;
            for (i64 b = 0; b < count; ++b) {
                const f64 c = first + static_cast<f64>(b) * BAR_PERIOD_M;
                const f64 h = 0.5 * BAR_M;
                bars.push_back({add(p0, scaled(n, c - h)), add(p1, scaled(n, c - h)), add(p1, scaled(n, c + h)),
                                add(p0, scaled(n, c + h))});
            }
        }
    }
    if (bars.empty()) {
        return {};
    }
    std::vector<PlanarArea> each;
    each.reserve(bars.size());
    for (const Polyline2 &bar : bars) {
        each.push_back(PlanarArea::fromRings({bar}));
    }
    return unionOf(each).intersect(carriageway.buffered(-0.15, AreaJoin::Round));
}

std::vector<RoadAreaLine> RoadPlan::markings(const std::vector<usize> &chosen, const PlanarArea &carriageway) const {
    PlanarArea keep = carriageway.buffered(-0.5, AreaJoin::Round);
    if (keep.empty()) {
        return {};
    }
    // Centre lines stop short of junctions.
    const std::array<f64, 4> b = keep.bounds();
    std::vector<PlanarArea> zones;
    for (const Zone &zone : zones_) {
        const f64 r = zone.radius;
        if (b[0] - r <= zone.point[0] && zone.point[0] <= b[2] + r && b[1] - r <= zone.point[1] &&
            zone.point[1] <= b[3] + r) {
            zones.push_back(PlanarArea::disc(zone.point, r));
        }
    }
    keep = keep.subtract(unionOf(zones));
    std::vector<RoadAreaLine> lines;
    for (const usize i : chosen) {
        const RoadWay &way = ways_[i];
        if (way.marking == RoadMarking::NONE) {
            continue;
        }
        const i32 kind = way.marking == RoadMarking::DASHED ? RoadAreaLineKind::DASHED : RoadAreaLineKind::DOUBLE;
        // Pieces run the way's way, so the dash phase runs on along it.
        for (Polyline2 &coords : merged(PlanarLines::of({plans_[i]}).inside(keep))) {
            const f64 at = locate(plans_[i], coords.front());
            lines.push_back({kind, std::move(coords), at});
        }
    }
    return lines;
}

std::vector<RoadAreaLine> RoadPlan::piers(const std::vector<usize> &chosen, const PlanarArea &decks,
                                          const PlanarArea *avoid) const {
    // None stands on `avoid`'s roads below.
    const PlanarArea clear = avoid != nullptr ? avoid->buffered(1.0, AreaJoin::Round) : PlanarArea();
    std::vector<RoadAreaLine> lines;
    for (const usize i : chosen) {
        const RoadWay &way = ways_[i];
        const std::vector<f64> arc = arcOf(way.points);
        const f64 length = arc.back();
        if (!(way.span || way.elevated) || length < PIER_SPAN_M) {
            continue;
        }
        const i64 count = static_cast<i64>(floorDiv(length, PIER_SPACING_M));
        const f64 w = way.half_width;
        for (i64 k = 1; k <= count; ++k) {
            const f64 s = length * static_cast<f64>(k) / static_cast<f64>(count + 1);
            const Point2 p = interpolate(way.points, arc, s);
            const Point2 d = unitOf(sub(interpolate(way.points, arc, s + 0.5), interpolate(way.points, arc, s - 0.5)));
            const Point2 n = leftNormal(d);
            Polyline2 across{sub(p, scaled(n, w - 0.5)), add(p, scaled(n, w - 0.5))};
            const PlanarLines pier = PlanarLines::of({across});
            if (decks.contains(p) && pier.outside(decks).empty() && pier.inside(clear).empty()) {
                lines.push_back({RoadAreaLineKind::PIER, std::move(across), 0.0});
            }
        }
    }
    return lines;
}

} // namespace pcg
} // namespace vernon

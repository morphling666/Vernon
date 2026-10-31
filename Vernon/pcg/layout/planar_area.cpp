#include "planar_area.h"

#include <CDT.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <unordered_map>
#include <utility>

namespace vernon {
namespace pcg {

namespace {

using Clipper2Lib::ClipType;
using Clipper2Lib::FillRule;
using Clipper2Lib::Path64;
using Clipper2Lib::Paths64;
using Clipper2Lib::Point64;

constexpr f64 PI = 3.14159265358979323846;
constexpr f64 MITRE_LIMIT = 5.0;

i64 toUnits(f64 v) { return static_cast<i64>(std::llround(v * PlanarArea::SCALE)); }
f64 toMeters(i64 v) { return static_cast<f64>(v) / PlanarArea::SCALE; }
Point64 toPoint(Point2 p) { return {toUnits(p[0]), toUnits(p[1])}; }
Point2 toPoint2(const Point64 &p) { return {toMeters(p.x), toMeters(p.y)}; }

Path64 toPath(const Polyline2 &line) {
    Path64 path;
    path.reserve(line.size());
    for (const Point2 &p : line) {
        const Point64 q = toPoint(p);
        if (path.empty() || path.back() != q) {
            path.push_back(q);
        }
    }
    return path;
}

Polyline2 toPolyline(const Path64 &path) {
    Polyline2 out;
    out.reserve(path.size());
    for (const Point64 &p : path) {
        out.push_back(toPoint2(p));
    }
    return out;
}

/// The number of chords a full turn of `radius` takes to stay within the arc tolerance.
i64 arcSteps(f64 radius) {
    const f64 ratio = std::clamp(1.0 - PlanarArea::ARC_TOLERANCE_M / std::max(radius, 1e-9), -1.0, 1.0);
    const f64 step = std::acos(ratio);
    return std::max<i64>(8, static_cast<i64>(std::ceil(2.0 * PI / std::max(step, 1e-6))));
}

Paths64 run(ClipType type, const Paths64 &subjects, const Paths64 &clips) {
    Clipper2Lib::Clipper64 clipper;
    clipper.AddSubject(subjects);
    clipper.AddClip(clips);
    Paths64 out;
    clipper.Execute(type, FillRule::NonZero, out);
    return out;
}

Paths64 concat(const std::vector<const Paths64 *> &all) {
    Paths64 out;
    for (const Paths64 *paths : all) {
        out.insert(out.end(), paths->begin(), paths->end());
    }
    return out;
}

f64 segmentDistance2(Point2 p, Point2 a, Point2 b) {
    const f64 abx = b[0] - a[0];
    const f64 aby = b[1] - a[1];
    const f64 len2 = abx * abx + aby * aby;
    const f64 t = len2 > 0.0 ? std::clamp(((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / len2, 0.0, 1.0) : 0.0;
    const f64 dx = p[0] - a[0] - t * abx;
    const f64 dy = p[1] - a[1] - t * aby;
    return dx * dx + dy * dy;
}

f64 pathLength(const Path64 &path, bool closed) {
    f64 total = 0.0;
    const usize n = path.size();
    for (usize k = 0; k + 1 < n + (closed ? 1 : 0); ++k) {
        const Point64 &a = path[k];
        const Point64 &b = path[(k + 1) % n];
        total += std::hypot(static_cast<f64>(b.x - a.x), static_cast<f64>(b.y - a.y));
    }
    return total / PlanarArea::SCALE;
}

void collect(const Clipper2Lib::PolyPath64 &node, std::vector<Paths64> &parts) {
    for (usize i = 0; i < node.Count(); ++i) {
        const Clipper2Lib::PolyPath64 &outer = *node.Child(i);
        Paths64 part{outer.Polygon()};
        for (usize j = 0; j < outer.Count(); ++j) {
            const Clipper2Lib::PolyPath64 &hole = *outer.Child(j);
            part.push_back(hole.Polygon());
            collect(hole, parts);
        }
        parts.push_back(std::move(part));
    }
}

/// Each polygon of `paths` with its holes, outer ring first.
std::vector<Paths64> partsOf(const Paths64 &paths) {
    Clipper2Lib::Clipper64 clipper;
    clipper.AddSubject(paths);
    Clipper2Lib::PolyTree64 tree;
    clipper.Execute(ClipType::Union, FillRule::NonZero, tree);
    std::vector<Paths64> parts;
    collect(tree, parts);
    return parts;
}

} // namespace

PlanarArea PlanarArea::fromRings(const std::vector<Polyline2> &rings) {
    Paths64 paths;
    for (const Polyline2 &ring : rings) {
        Path64 path = toPath(ring);
        if (path.size() >= 2 && path.front() == path.back()) {
            path.pop_back();
        }
        if (path.size() >= 3) {
            paths.push_back(std::move(path));
        }
    }
    return PlanarArea(Clipper2Lib::Union(paths, FillRule::EvenOdd));
}

PlanarArea PlanarArea::box(Point2 lo, Point2 hi) {
    if (!(hi[0] > lo[0]) || !(hi[1] > lo[1])) {
        return {};
    }
    return PlanarArea(Paths64{Path64{toPoint(lo), toPoint({hi[0], lo[1]}), toPoint(hi), toPoint({lo[0], hi[1]})}});
}

PlanarArea PlanarArea::disc(Point2 center, f64 radius) {
    if (!(radius > 0.0)) {
        return {};
    }
    const i64 steps = arcSteps(radius);
    Path64 path;
    for (i64 k = 0; k < steps; ++k) {
        const f64 angle = 2.0 * PI * static_cast<f64>(k) / static_cast<f64>(steps);
        path.push_back(toPoint({center[0] + radius * std::cos(angle), center[1] + radius * std::sin(angle)}));
    }
    return PlanarArea(Paths64{std::move(path)});
}

PlanarArea PlanarArea::strip(const Polyline2 &line, f64 half_width, LineCap cap) {
    if (line.empty() || !(half_width > 0.0)) {
        return {};
    }
    const Path64 path = toPath(line);
    if (path.size() == 1) {
        return disc(toPoint2(path.front()), half_width);
    }
    Clipper2Lib::ClipperOffset offset(MITRE_LIMIT, ARC_TOLERANCE_M * SCALE);
    offset.AddPath(path, Clipper2Lib::JoinType::Round,
                   cap == LineCap::Flat ? Clipper2Lib::EndType::Butt : Clipper2Lib::EndType::Round);
    Paths64 out;
    offset.Execute(half_width * SCALE, out);
    return PlanarArea(std::move(out));
}

PlanarArea PlanarArea::leftSide(const Polyline2 &line, f64 reach) {
    const Polyline2 points = toPolyline(toPath(line));
    if (points.size() < 2 || !(reach > 0.0)) {
        return {};
    }
    // A rectangle per segment on its left, and a wedge where the line turns right, which opens a gap between
    // them; where it turns left they overlap and the union takes care of it.
    Paths64 pieces;
    std::vector<Point2> normals;
    for (usize k = 0; k + 1 < points.size(); ++k) {
        const Point2 a = points[k];
        const Point2 b = points[k + 1];
        const f64 length = std::hypot(b[0] - a[0], b[1] - a[1]);
        const Point2 n{-(b[1] - a[1]) / length * reach, (b[0] - a[0]) / length * reach};
        normals.push_back(n);
        pieces.push_back(
            Path64{toPoint(a), toPoint(b), toPoint({b[0] + n[0], b[1] + n[1]}), toPoint({a[0] + n[0], a[1] + n[1]})});
    }
    for (usize k = 1; k + 1 < points.size(); ++k) {
        const Point2 n0 = normals[k - 1];
        const Point2 n1 = normals[k];
        const f64 turn = std::atan2(n0[0] * n1[1] - n0[1] * n1[0], n0[0] * n1[0] + n0[1] * n1[1]);
        if (turn >= 0.0) {
            continue;
        }
        const Point2 v = points[k];
        const i64 steps =
            std::max<i64>(1, static_cast<i64>(std::ceil(-turn / (2.0 * PI) * static_cast<f64>(arcSteps(reach)))));
        Path64 wedge{toPoint(v)};
        for (i64 s = 0; s <= steps; ++s) {
            const f64 angle = turn * static_cast<f64>(s) / static_cast<f64>(steps);
            const f64 c = std::cos(angle);
            const f64 si = std::sin(angle);
            wedge.push_back(toPoint({v[0] + n0[0] * c - n0[1] * si, v[1] + n0[0] * si + n0[1] * c}));
        }
        pieces.push_back(std::move(wedge));
    }
    return PlanarArea(Clipper2Lib::Union(pieces, FillRule::NonZero));
}

PlanarArea PlanarArea::unionAll(const std::vector<const PlanarArea *> &areas) {
    std::vector<const Paths64 *> all;
    for (const PlanarArea *area : areas) {
        all.push_back(&area->paths_);
    }
    return PlanarArea(Clipper2Lib::Union(concat(all), FillRule::NonZero));
}

PlanarArea PlanarArea::unite(const PlanarArea &other) const {
    if (other.empty()) {
        return *this;
    }
    if (empty()) {
        return other;
    }
    return PlanarArea(run(ClipType::Union, paths_, other.paths_));
}

PlanarArea PlanarArea::intersect(const PlanarArea &other) const {
    if (empty() || other.empty()) {
        return {};
    }
    return PlanarArea(run(ClipType::Intersection, paths_, other.paths_));
}

PlanarArea PlanarArea::subtract(const PlanarArea &other) const {
    if (empty() || other.empty()) {
        return *this;
    }
    return PlanarArea(run(ClipType::Difference, paths_, other.paths_));
}

PlanarArea PlanarArea::buffered(f64 distance, AreaJoin join) const {
    if (empty() || distance == 0.0) {
        return *this;
    }
    Clipper2Lib::ClipperOffset offset(MITRE_LIMIT, ARC_TOLERANCE_M * SCALE);
    offset.AddPaths(paths_, join == AreaJoin::Round ? Clipper2Lib::JoinType::Round : Clipper2Lib::JoinType::Miter,
                    Clipper2Lib::EndType::Polygon);
    Paths64 out;
    offset.Execute(distance * SCALE, out);
    return PlanarArea(std::move(out));
}

std::vector<PlanarArea> PlanarArea::parts() const {
    std::vector<PlanarArea> out;
    for (Paths64 &part : partsOf(paths_)) {
        out.push_back(PlanarArea(std::move(part)));
    }
    return out;
}

std::vector<PlanarArea> PlanarArea::holes() const {
    std::vector<PlanarArea> out;
    for (const Paths64 &part : partsOf(paths_)) {
        for (usize k = 1; k < part.size(); ++k) {
            Path64 hole = part[k];
            std::reverse(hole.begin(), hole.end());
            out.push_back(PlanarArea(Paths64{std::move(hole)}));
        }
    }
    return out;
}

PlanarArea PlanarArea::filled(f64 max_area) const {
    Paths64 kept;
    for (const Paths64 &part : partsOf(paths_)) {
        kept.push_back(part.front());
        for (usize k = 1; k < part.size(); ++k) {
            if (std::abs(Clipper2Lib::Area(part[k])) / (SCALE * SCALE) > max_area) {
                kept.push_back(part[k]);
            }
        }
    }
    return PlanarArea(std::move(kept));
}

PlanarArea PlanarArea::withoutParts(f64 min_area) const {
    Paths64 kept;
    for (const Paths64 &part : partsOf(paths_)) {
        if (Clipper2Lib::Area(part) / (SCALE * SCALE) > min_area) {
            kept.insert(kept.end(), part.begin(), part.end());
        }
    }
    return PlanarArea(std::move(kept));
}

f64 PlanarArea::area() const { return Clipper2Lib::Area(paths_) / (SCALE * SCALE); }

f64 PlanarArea::perimeter() const {
    f64 total = 0.0;
    for (const Path64 &path : paths_) {
        total += pathLength(path, true);
    }
    return total;
}

std::array<f64, 4> PlanarArea::bounds() const {
    if (empty()) {
        return {0.0, 0.0, 0.0, 0.0};
    }
    const Clipper2Lib::Rect64 r = Clipper2Lib::GetBounds(paths_);
    return {toMeters(r.left), toMeters(r.top), toMeters(r.right), toMeters(r.bottom)};
}

bool PlanarArea::contains(Point2 point) const {
    const Point64 p = toPoint(point);
    i64 winding = 0;
    for (const Path64 &path : paths_) {
        switch (Clipper2Lib::PointInPolygon(p, path)) {
        case Clipper2Lib::PointInPolygonResult::IsOn:
            return false;
        case Clipper2Lib::PointInPolygonResult::IsInside:
            winding += Clipper2Lib::Area(path) > 0.0 ? 1 : -1;
            break;
        case Clipper2Lib::PointInPolygonResult::IsOutside:
            break;
        }
    }
    return winding > 0;
}

f64 PlanarArea::distance(Point2 point) const {
    if (empty()) {
        return std::numeric_limits<f64>::infinity();
    }
    if (contains(point)) {
        return 0.0;
    }
    f64 nearest = std::numeric_limits<f64>::infinity();
    for (const Path64 &path : paths_) {
        for (usize k = 0; k < path.size(); ++k) {
            nearest =
                std::min(nearest, segmentDistance2(point, toPoint2(path[k]), toPoint2(path[(k + 1) % path.size()])));
        }
    }
    return std::sqrt(nearest);
}

Option<Point2> PlanarArea::interiorPoint() const {
    const std::vector<Paths64> parts = partsOf(paths_);
    if (parts.empty()) {
        return none;
    }
    const Paths64 &part = *std::max_element(parts.begin(), parts.end(), [](const Paths64 &a, const Paths64 &b) {
        return Clipper2Lib::Area(a) < Clipper2Lib::Area(b);
    });
    const Clipper2Lib::Rect64 r = Clipper2Lib::GetBounds(part);
    // Half a unit off the grid, so the row meets no vertex.
    const f64 y = 0.5 * static_cast<f64>(r.top + r.bottom) + 0.5;
    std::vector<f64> xs;
    for (const Path64 &path : part) {
        for (usize k = 0; k < path.size(); ++k) {
            const Point64 &a = path[k];
            const Point64 &b = path[(k + 1) % path.size()];
            if ((static_cast<f64>(a.y) < y) != (static_cast<f64>(b.y) < y)) {
                const f64 t = (y - static_cast<f64>(a.y)) / static_cast<f64>(b.y - a.y);
                xs.push_back(static_cast<f64>(a.x) + t * static_cast<f64>(b.x - a.x));
            }
        }
    }
    std::sort(xs.begin(), xs.end());
    f64 widest = -1.0;
    Point2 best = toPoint2(part.front().front());
    for (usize k = 0; k + 1 < xs.size(); k += 2) {
        if (xs[k + 1] - xs[k] > widest) {
            widest = xs[k + 1] - xs[k];
            best = {0.5 * (xs[k] + xs[k + 1]) / SCALE, y / SCALE};
        }
    }
    return best;
}

Result<Unit, std::string> PlanarArea::validate() const {
    for (const Path64 &path : paths_) {
        if (path.size() < 3) {
            return Err(std::string("a ring has fewer than three points"));
        }
    }
    for (const Paths64 &part : partsOf(paths_)) {
        if (Clipper2Lib::Area(part.front()) <= 0.0) {
            return Err(std::string("an outer ring runs clockwise"));
        }
        for (usize k = 1; k < part.size(); ++k) {
            if (Clipper2Lib::Area(part[k]) >= 0.0) {
                return Err(std::string("a hole runs counterclockwise"));
            }
        }
    }
    if (std::abs(Clipper2Lib::Area(Clipper2Lib::Union(paths_, FillRule::NonZero)) - Clipper2Lib::Area(paths_)) >
        static_cast<f64>(paths_.size())) {
        return Err(std::string("the rings overlap"));
    }
    return Ok(unit);
}

std::vector<Polyline2> PlanarArea::rings() const {
    std::vector<Polyline2> out;
    for (const Path64 &path : paths_) {
        Polyline2 ring = toPolyline(path);
        ring.push_back(ring.front());
        out.push_back(std::move(ring));
    }
    return out;
}

PlanarLines PlanarArea::boundary() const { return PlanarLines::of(rings()); }

Result<std::vector<std::array<Point2, 3>>, std::string> PlanarArea::triangles(Point2 lo, Point2 hi, f64 cell,
                                                                              f64 outline) const {
    if (!(cell > 0.0) || !(outline > 0.0)) {
        return Err(std::string("cell and outline must be positive"));
    }
    std::vector<std::array<Point2, 3>> out;
    const Paths64 held = Clipper2Lib::RectClip(
        Clipper2Lib::Rect64(toUnits(lo[0]), toUnits(lo[1]), toUnits(hi[0]), toUnits(hi[1])), paths_);
    if (held.empty()) {
        return Ok(std::move(out));
    }
    for (f64 x = lo[0]; x < hi[0] - 1e-9; x += cell) {
        for (f64 y = lo[1]; y < hi[1] - 1e-9; y += cell) {
            const Clipper2Lib::Rect64 rect(toUnits(x), toUnits(y), toUnits(std::min(x + cell, hi[0])),
                                           toUnits(std::min(y + cell, hi[1])));
            const Paths64 piece = Clipper2Lib::RectClip(rect, held);
            if (piece.empty()) {
                continue;
            }
            std::vector<CDT::V2d<f64>> vertices;
            std::vector<CDT::Edge> edges;
            for (const Path64 &path : piece) {
                const usize first = vertices.size();
                for (usize k = 0; k < path.size(); ++k) {
                    const Point2 a = toPoint2(path[k]);
                    const Point2 b = toPoint2(path[(k + 1) % path.size()]);
                    const i64 steps =
                        std::max<i64>(1, static_cast<i64>(std::ceil(std::hypot(b[0] - a[0], b[1] - a[1]) / outline)));
                    for (i64 s = 0; s < steps; ++s) {
                        const f64 t = static_cast<f64>(s) / static_cast<f64>(steps);
                        vertices.push_back({a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t});
                    }
                }
                const usize count = vertices.size() - first;
                for (usize k = 0; k < count; ++k) {
                    edges.emplace_back(static_cast<CDT::VertInd>(first + k),
                                       static_cast<CDT::VertInd>(first + (k + 1) % count));
                }
            }
            CDT::RemoveDuplicatesAndRemapEdges(vertices, edges);
            try {
                CDT::Triangulation<f64> cdt(CDT::VertexInsertionOrder::Auto,
                                            CDT::IntersectingConstraintEdges::TryResolve, 0.0);
                cdt.insertVertices(vertices);
                cdt.insertEdges(edges);
                cdt.eraseOuterTrianglesAndHoles();
                for (const CDT::Triangle &tri : cdt.triangles) {
                    std::array<Point2, 3> corners{};
                    for (usize c = 0; c < 3; ++c) {
                        const CDT::V2d<f64> &v = cdt.vertices[tri.vertices[c]];
                        corners[c] = {v.x, v.y};
                    }
                    const f64 cross = (corners[1][0] - corners[0][0]) * (corners[2][1] - corners[0][1]) -
                                      (corners[1][1] - corners[0][1]) * (corners[2][0] - corners[0][0]);
                    if (std::abs(cross) < 1e-6) {
                        continue;
                    }
                    if (cross < 0.0) {
                        std::swap(corners[1], corners[2]);
                    }
                    out.push_back(corners);
                }
            } catch (const std::exception &error) {
                return Err("triangulating a cell at (" + std::to_string(x) + ", " + std::to_string(y) +
                           ") failed: " + error.what());
            }
        }
    }
    return Ok(std::move(out));
}

PlanarLines PlanarLines::of(const std::vector<Polyline2> &lines) {
    Paths64 paths;
    for (const Polyline2 &line : lines) {
        Path64 path = toPath(line);
        if (path.size() >= 2) {
            paths.push_back(std::move(path));
        }
    }
    return PlanarLines(std::move(paths));
}

PlanarLines PlanarLines::clip(const PlanarArea &area, ClipType type) const {
    if (empty()) {
        return {};
    }
    if (area.empty()) {
        return type == ClipType::Intersection ? PlanarLines() : *this;
    }
    Clipper2Lib::Clipper64 clipper;
    clipper.AddOpenSubject(paths_);
    clipper.AddClip(area.paths());
    Paths64 closed;
    Paths64 open;
    clipper.Execute(type, FillRule::NonZero, closed, open);

    // Clipper builds open pieces along its sweep, not along their lines, so each piece is turned back to run the
    // way the segment it lies on does.
    std::unordered_map<i64, std::vector<std::pair<usize, usize>>> at;
    const auto key = [](const Point64 &p) { return p.x * 73856093LL ^ p.y * 19349663LL; };
    for (usize s = 0; s < paths_.size(); ++s) {
        for (usize k = 0; k < paths_[s].size(); ++k) {
            at[key(paths_[s][k])].emplace_back(s, k);
        }
    }
    const auto direction = [&](Point2 p, Point2 q) {
        // The source segment nearest the piece's first edge, and whether the edge runs with it.
        const Point2 mid{0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1])};
        f64 best = std::numeric_limits<f64>::infinity();
        f64 along = 1.0;
        const auto consider = [&](const Path64 &path, usize k) {
            const Point2 a = toPoint2(path[k]);
            const Point2 b = toPoint2(path[k + 1]);
            const f64 d = segmentDistance2(mid, a, b);
            if (d < best) {
                best = d;
                along = (q[0] - p[0]) * (b[0] - a[0]) + (q[1] - p[1]) * (b[1] - a[1]);
            }
        };
        for (const Point2 &end : {p, q}) {
            const auto found = at.find(key(toPoint(end)));
            if (found == at.end()) {
                continue;
            }
            for (const auto &[s, k] : found->second) {
                if (k > 0) {
                    consider(paths_[s], k - 1);
                }
                if (k + 1 < paths_[s].size()) {
                    consider(paths_[s], k);
                }
            }
        }
        if (!std::isfinite(best)) {
            for (const Path64 &path : paths_) {
                for (usize k = 0; k + 1 < path.size(); ++k) {
                    consider(path, k);
                }
            }
        }
        return along >= 0.0;
    };
    for (Path64 &piece : open) {
        if (piece.size() >= 2 && !direction(toPoint2(piece[0]), toPoint2(piece[1]))) {
            std::reverse(piece.begin(), piece.end());
        }
    }
    return PlanarLines(std::move(open));
}

PlanarLines PlanarLines::inside(const PlanarArea &area) const { return clip(area, ClipType::Intersection); }

PlanarLines PlanarLines::outside(const PlanarArea &area) const { return clip(area, ClipType::Difference); }

PlanarLines PlanarLines::clipped(Point2 lo, Point2 hi) const {
    // Liang-Barsky per segment, pieces kept in order: RectClipLines may hand pieces back reversed.
    Paths64 out;
    for (const Path64 &path : paths_) {
        Polyline2 piece;
        const auto flush = [&] {
            Path64 p = toPath(piece);
            if (p.size() >= 2) {
                out.push_back(std::move(p));
            }
            piece.clear();
        };
        for (usize k = 0; k + 1 < path.size(); ++k) {
            const Point2 a = toPoint2(path[k]);
            const Point2 b = toPoint2(path[k + 1]);
            f64 t0 = 0.0;
            f64 t1 = 1.0;
            const f64 d[2] = {b[0] - a[0], b[1] - a[1]};
            bool visible = true;
            for (usize axis = 0; axis < 2 && visible; ++axis) {
                for (const auto &[edge, sign] : {std::pair{lo[axis], -1.0}, std::pair{hi[axis], 1.0}}) {
                    const f64 p = sign * d[axis];
                    const f64 q = sign * (edge - a[axis]);
                    if (p == 0.0) {
                        if (q < 0.0) {
                            visible = false;
                        }
                        continue;
                    }
                    const f64 t = q / p;
                    if (p < 0.0) {
                        t0 = std::max(t0, t);
                    } else {
                        t1 = std::min(t1, t);
                    }
                }
            }
            if (!visible || t0 > t1) {
                flush();
                continue;
            }
            const Point2 s{a[0] + d[0] * t0, a[1] + d[1] * t0};
            const Point2 e{a[0] + d[0] * t1, a[1] + d[1] * t1};
            if (t0 > 0.0) {
                flush();
            }
            if (piece.empty()) {
                piece.push_back(s);
            }
            piece.push_back(e);
            if (t1 < 1.0) {
                flush();
            }
        }
        flush();
    }
    return PlanarLines(std::move(out));
}

PlanarLines PlanarLines::merged() const {
    std::map<std::pair<i64, i64>, std::vector<usize>> starts;
    std::map<std::pair<i64, i64>, std::vector<usize>> ends;
    const auto key = [](const Point64 &p) { return std::pair{p.x, p.y}; };
    for (usize i = 0; i < paths_.size(); ++i) {
        starts[key(paths_[i].front())].push_back(i);
        ends[key(paths_[i].back())].push_back(i);
    }
    // A piece runs on into the one starting where it ends when no other piece starts or ends there.
    const auto next = [&](usize i) -> i64 {
        const auto k = key(paths_[i].back());
        const auto s = starts.find(k);
        if (s == starts.end() || s->second.size() != 1 || ends[k].size() != 1 || s->second.front() == i) {
            return -1;
        }
        return static_cast<i64>(s->second.front());
    };
    std::vector<i64> following(paths_.size());
    std::vector<bool> has_previous(paths_.size(), false);
    for (usize i = 0; i < paths_.size(); ++i) {
        following[i] = next(i);
        if (following[i] >= 0) {
            has_previous[static_cast<usize>(following[i])] = true;
        }
    }
    Paths64 out;
    std::vector<bool> used(paths_.size(), false);
    const auto walk = [&](usize first) {
        Path64 line = paths_[first];
        used[first] = true;
        for (i64 at = following[first]; at >= 0 && !used[static_cast<usize>(at)];
             at = following[static_cast<usize>(at)]) {
            const Path64 &piece = paths_[static_cast<usize>(at)];
            line.insert(line.end(), piece.begin() + 1, piece.end());
            used[static_cast<usize>(at)] = true;
        }
        out.push_back(std::move(line));
    };
    for (usize i = 0; i < paths_.size(); ++i) {
        if (!used[i] && !has_previous[i]) {
            walk(i);
        }
    }
    // What is left runs in loops, which have no first piece.
    for (usize i = 0; i < paths_.size(); ++i) {
        if (!used[i]) {
            walk(i);
        }
    }
    return PlanarLines(std::move(out));
}

f64 PlanarLines::length() const {
    f64 total = 0.0;
    for (const Path64 &path : paths_) {
        total += pathLength(path, false);
    }
    return total;
}

std::vector<Polyline2> PlanarLines::lines() const {
    std::vector<Polyline2> out;
    for (const Path64 &path : paths_) {
        out.push_back(toPolyline(path));
    }
    return out;
}

Polyline2 simplifyLine(const Polyline2 &line, f64 tolerance) {
    if (line.size() <= 2) {
        return line;
    }
    std::vector<bool> keep(line.size(), false);
    keep.front() = true;
    keep.back() = true;
    std::vector<std::pair<usize, usize>> stack{{0, line.size() - 1}};
    const f64 tolerance2 = tolerance * tolerance;
    while (!stack.empty()) {
        const auto [first, last] = stack.back();
        stack.pop_back();
        f64 worst = -1.0;
        usize at = first;
        for (usize k = first + 1; k < last; ++k) {
            const f64 d = segmentDistance2(line[k], line[first], line[last]);
            if (d > worst) {
                worst = d;
                at = k;
            }
        }
        if (worst > tolerance2) {
            keep[at] = true;
            stack.emplace_back(first, at);
            stack.emplace_back(at, last);
        }
    }
    Polyline2 out;
    for (usize k = 0; k < line.size(); ++k) {
        if (keep[k]) {
            out.push_back(line[k]);
        }
    }
    return out;
}

} // namespace pcg
} // namespace vernon

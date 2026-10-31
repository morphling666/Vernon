#include "footprint_index.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

// The tests must round as placement's NumPy reference did, so a product is never fused into a sum.
#if defined(__clang__)
#pragma clang fp contract(off)
#elif defined(_MSC_VER)
#pragma fp_contract(off)
#endif

namespace vernon {
namespace pcg {

namespace {

constexpr f64 UNBOUNDED_CELL_M = 24.0;

i64 cellKey(i64 x, i64 y) {
    return static_cast<i64>((static_cast<u64>(x) << 32U) | (static_cast<u64>(y) & 0xFFFFFFFFULL));
}

bool boxCircleOverlap(const Footprint &box, Point2 forward, Point2 side, const Footprint &circle) {
    const f64 rx = circle.center[0] - box.center[0];
    const f64 ry = circle.center[1] - box.center[1];
    const f64 lx = rx * forward[0] + ry * forward[1];
    const f64 ly = rx * side[0] + ry * side[1];
    const f64 hx = (*box.box)[0] * 0.5;
    const f64 hy = (*box.box)[1] * 0.5;
    const f64 dx = lx - std::clamp(lx, -hx, hx);
    const f64 dy = ly - std::clamp(ly, -hy, hy);
    return dx * dx + dy * dy < circle.radius * circle.radius;
}

std::array<f64, 2> project(const std::array<Point2, 4> &corners, Point2 axis) {
    std::array<f64, 2> range{std::numeric_limits<f64>::infinity(), -std::numeric_limits<f64>::infinity()};
    for (const Point2 &c : corners) {
        const f64 v = c[0] * axis[0] + c[1] * axis[1];
        range[0] = std::min(range[0], v);
        range[1] = std::max(range[1], v);
    }
    return range;
}

} // namespace

Result<FootprintIndex, std::string> FootprintIndex::build(Option<std::array<Point2, 2>> bounds, u32 grid_size) {
    if (grid_size == 0) {
        return Err(std::string("grid size must be positive"));
    }
    FootprintIndex index;
    index.grid_size_ = grid_size;
    if (bounds) {
        const auto [lo, hi] = *bounds;
        for (usize axis = 0; axis < 2; ++axis) {
            if (!std::isfinite(lo[axis]) || !std::isfinite(hi[axis]) || lo[axis] > hi[axis]) {
                return Err(std::string("bounds must be finite, low before high"));
            }
            const f64 extent = hi[axis] - lo[axis];
            index.cell_[axis] = (extent <= 1e-9 ? 1.0 : extent) / static_cast<f64>(grid_size);
        }
        index.bounds_ = bounds;
    } else {
        index.cell_ = {UNBOUNDED_CELL_M, UNBOUNDED_CELL_M};
    }
    return Ok(std::move(index));
}

FootprintIndex::Shape FootprintIndex::shapeOf(const Footprint &footprint) {
    Shape shape{footprint, {std::cos(footprint.yaw), std::sin(footprint.yaw)}, {}, {}, {}, {}, footprint.radius};
    shape.side = {-shape.forward[1], shape.forward[0]};
    if (!footprint.box) {
        shape.lo = {footprint.center[0] - footprint.radius, footprint.center[1] - footprint.radius};
        shape.hi = {footprint.center[0] + footprint.radius, footprint.center[1] + footprint.radius};
        return shape;
    }
    const f64 hx = (*footprint.box)[0] * 0.5;
    const f64 hy = (*footprint.box)[1] * 0.5;
    constexpr std::array<std::array<f64, 2>, 4> signs{{{1.0, 1.0}, {1.0, -1.0}, {-1.0, -1.0}, {-1.0, 1.0}}};
    shape.lo = {std::numeric_limits<f64>::infinity(), std::numeric_limits<f64>::infinity()};
    shape.hi = {-std::numeric_limits<f64>::infinity(), -std::numeric_limits<f64>::infinity()};
    for (usize k = 0; k < 4; ++k) {
        for (usize axis = 0; axis < 2; ++axis) {
            const f64 v =
                footprint.center[axis] + shape.forward[axis] * signs[k][0] * hx + shape.side[axis] * signs[k][1] * hy;
            shape.corners[k][axis] = v;
            shape.lo[axis] = std::min(shape.lo[axis], v);
            shape.hi[axis] = std::max(shape.hi[axis], v);
        }
    }
    shape.reach = std::max(footprint.radius, std::sqrt(hx * hx + hy * hy));
    return shape;
}

bool FootprintIndex::overlap(const Shape &a, const Shape &b) {
    const f64 dx = a.footprint.center[0] - b.footprint.center[0];
    const f64 dy = a.footprint.center[1] - b.footprint.center[1];
    const f64 reach = a.reach + b.reach;
    if (dx * dx + dy * dy >= reach * reach) {
        return false;
    }
    const bool a_box = a.footprint.box.has_value();
    const bool b_box = b.footprint.box.has_value();
    if (a_box && b_box) {
        for (const Point2 &axis : {a.forward, a.side, b.forward, b.side}) {
            const auto [min_a, max_a] = project(a.corners, axis);
            const auto [min_b, max_b] = project(b.corners, axis);
            if (max_a <= min_b || max_b <= min_a) {
                return false;
            }
        }
        return true;
    }
    if (a_box) {
        return boxCircleOverlap(a.footprint, a.forward, a.side, b.footprint);
    }
    if (b_box) {
        return boxCircleOverlap(b.footprint, b.forward, b.side, a.footprint);
    }
    return true;
}

std::array<i64, 4> FootprintIndex::cellRange(Point2 lo, Point2 hi) const {
    std::array<i64, 4> range{};
    for (usize axis = 0; axis < 2; ++axis) {
        f64 a = lo[axis];
        f64 b = hi[axis];
        i64 first = 0;
        i64 last = 0;
        if (bounds_) {
            const f64 low = (*bounds_)[0][axis];
            const f64 high = (*bounds_)[1][axis];
            a = std::clamp(a, low, high);
            b = std::clamp(b, low, high);
            const i64 top = static_cast<i64>(grid_size_) - 1;
            first = std::clamp(static_cast<i64>(std::floor((std::min(a, b) - low) / cell_[axis])), i64{0}, top);
            last = std::clamp(static_cast<i64>(std::floor((std::max(a, b) - low) / cell_[axis])), i64{0}, top);
        } else {
            first = static_cast<i64>(std::floor(a / cell_[axis]));
            last = static_cast<i64>(std::floor(b / cell_[axis]));
        }
        range[axis * 2] = first;
        range[axis * 2 + 1] = last;
    }
    return range;
}

u32 FootprintIndex::insert(const Footprint &footprint) {
    const u32 id = size();
    shapes_.push_back(shapeOf(footprint));
    const auto [x0, x1, y0, y1] = cellRange(shapes_.back().lo, shapes_.back().hi);
    for (i64 x = x0; x <= x1; ++x) {
        for (i64 y = y0; y <= y1; ++y) {
            cells_[cellKey(x, y)].push_back(id);
        }
    }
    return id;
}

template <typename Visit> bool FootprintIndex::visitCandidates(const Shape &shape, Visit &&visit) const {
    const auto [x0, x1, y0, y1] = cellRange(shape.lo, shape.hi);
    std::vector<u32> candidates;
    for (i64 x = x0; x <= x1; ++x) {
        for (i64 y = y0; y <= y1; ++y) {
            const auto cell = cells_.find(cellKey(x, y));
            if (cell != cells_.end()) {
                candidates.insert(candidates.end(), cell->second.begin(), cell->second.end());
            }
        }
    }
    // A footprint spanning several cells is met once per cell.
    std::sort(candidates.begin(), candidates.end());
    candidates.erase(std::unique(candidates.begin(), candidates.end()), candidates.end());
    for (const u32 id : candidates) {
        if (overlap(shape, shapes_[id]) && visit(id)) {
            return true;
        }
    }
    return false;
}

std::vector<u32> FootprintIndex::overlapping(const Footprint &footprint) const {
    std::vector<u32> out;
    visitCandidates(shapeOf(footprint), [&](u32 id) {
        out.push_back(id);
        return false;
    });
    return out;
}

bool FootprintIndex::overlapsAny(const Footprint &footprint) const {
    return visitCandidates(shapeOf(footprint), [](u32) { return true; });
}

Result<Unit, std::string> FootprintIndex::validate() const {
    std::vector<usize> seen(shapes_.size(), 0);
    for (const auto &[key, ids] : cells_) {
        for (const u32 id : ids) {
            if (id >= shapes_.size()) {
                return Err("cell holds footprint " + std::to_string(id) + " of " + std::to_string(shapes_.size()));
            }
            const auto [x0, x1, y0, y1] = cellRange(shapes_[id].lo, shapes_[id].hi);
            bool covered = false;
            for (i64 x = x0; x <= x1 && !covered; ++x) {
                for (i64 y = y0; y <= y1 && !covered; ++y) {
                    covered = cellKey(x, y) == key;
                }
            }
            if (!covered) {
                return Err("footprint " + std::to_string(id) + " is in a cell its box misses");
            }
            ++seen[id];
        }
    }
    for (u32 id = 0; id < shapes_.size(); ++id) {
        const auto [x0, x1, y0, y1] = cellRange(shapes_[id].lo, shapes_[id].hi);
        if (seen[id] != static_cast<usize>((x1 - x0 + 1) * (y1 - y0 + 1))) {
            return Err("footprint " + std::to_string(id) + " is not in each cell its box covers once");
        }
    }
    return Ok(unit);
}

} // namespace pcg
} // namespace vernon

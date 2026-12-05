#include "region_index.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

// The tests must round as numpy does (region_map.py's reference), so a product is never fused into a sum.
#if defined(__clang__)
#pragma clang fp contract(off)
#elif defined(_MSC_VER)
#pragma fp_contract(off)
#endif

namespace vernon {
namespace pcg {

namespace {

constexpr i64 MAX_CELLS_PER_AXIS = 1024;

std::string text(usize value) { return std::to_string(value); }

f64 segmentDistance(Point2 p, Point2 a, Point2 b) {
    const f64 abx = b[0] - a[0];
    const f64 aby = b[1] - a[1];
    const f64 length2 = abx * abx + aby * aby + 1e-18;
    const f64 apx = p[0] - a[0];
    const f64 apy = p[1] - a[1];
    const f64 t = std::clamp((apx * abx + apy * aby) / length2, 0.0, 1.0);
    const f64 dx = apx - t * abx;
    const f64 dy = apy - t * aby;
    return std::sqrt(dx * dx + dy * dy);
}

// The crossing rule of geometry.py's _points_in_polygon, so both agree on points on an edge.
bool crosses(Point2 p, Point2 a, Point2 b) {
    return ((a[1] > p[1]) != (b[1] > p[1])) && (p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1] + 1e-18) + a[0]);
}

bool finite(Point2 p) { return std::isfinite(p[0]) && std::isfinite(p[1]); }

} // namespace

Result<RegionIndex, std::string> RegionIndex::build(RegionShapes shapes, f64 cell_size) {
    if (!(cell_size > 0.0) || !std::isfinite(cell_size)) {
        return Err("cell size must be positive");
    }
    const usize rings = shapes.ring_region.size();
    if (shapes.ring_offsets.size() != rings + 1) {
        return Err("expected " + text(rings + 1) + " ring offsets, got " + text(shapes.ring_offsets.size()));
    }
    if (shapes.ring_offsets.front() != 0 || shapes.ring_offsets.back() != shapes.ring_points.size()) {
        return Err("ring offsets must run from 0 to the " + text(shapes.ring_points.size()) + " ring points");
    }
    for (usize r = 0; r < rings; ++r) {
        if (shapes.ring_offsets[r + 1] < shapes.ring_offsets[r] + 3) {
            return Err("ring " + text(r) + " has fewer than 3 points");
        }
        if (shapes.ring_region[r] >= shapes.region_count) {
            return Err("ring " + text(r) + " belongs to no region");
        }
    }
    const usize segments = shapes.segment_region.size();
    if (shapes.segment_starts.size() != segments || shapes.segment_ends.size() != segments ||
        shapes.segment_buffers.size() != segments) {
        return Err("segment starts, ends, buffers and regions differ in count");
    }
    for (usize s = 0; s < segments; ++s) {
        if (shapes.segment_region[s] >= shapes.region_count) {
            return Err("segment " + text(s) + " belongs to no region");
        }
        if (!(shapes.segment_buffers[s] >= 0.0) || !std::isfinite(shapes.segment_buffers[s]) ||
            !finite(shapes.segment_starts[s]) || !finite(shapes.segment_ends[s])) {
            return Err("segment " + text(s) + " is not finite or has a negative buffer");
        }
    }
    if (!std::all_of(shapes.ring_points.begin(), shapes.ring_points.end(), finite)) {
        return Err("ring points must be finite");
    }

    RegionIndex index;
    index.boxes_.reserve(rings + segments);
    for (usize r = 0; r < rings; ++r) {
        Box box{shapes.ring_points[shapes.ring_offsets[r]], shapes.ring_points[shapes.ring_offsets[r]]};
        for (u32 k = shapes.ring_offsets[r]; k < shapes.ring_offsets[r + 1]; ++k) {
            for (usize axis = 0; axis < 2; ++axis) {
                box.lo[axis] = std::min(box.lo[axis], shapes.ring_points[k][axis]);
                box.hi[axis] = std::max(box.hi[axis], shapes.ring_points[k][axis]);
            }
        }
        index.boxes_.push_back(box);
    }
    for (usize s = 0; s < segments; ++s) {
        const f64 buffer = shapes.segment_buffers[s];
        Box box;
        for (usize axis = 0; axis < 2; ++axis) {
            box.lo[axis] = std::min(shapes.segment_starts[s][axis], shapes.segment_ends[s][axis]) - buffer;
            box.hi[axis] = std::max(shapes.segment_starts[s][axis], shapes.segment_ends[s][axis]) + buffer;
        }
        index.boxes_.push_back(box);
    }

    index.region_ring_start_.assign(shapes.region_count + 1, 0);
    for (const u32 region : shapes.ring_region) {
        ++index.region_ring_start_[region + 1];
    }
    for (u32 region = 0; region < shapes.region_count; ++region) {
        index.region_ring_start_[region + 1] += index.region_ring_start_[region];
    }
    index.region_rings_.resize(rings);
    std::vector<u32> region_fill(index.region_ring_start_.begin(), index.region_ring_start_.end() - 1);
    for (usize r = 0; r < rings; ++r) {
        index.region_rings_[region_fill[shapes.ring_region[r]]++] = static_cast<u32>(r);
    }
    index.shapes_ = std::move(shapes);

    if (index.boxes_.empty()) {
        index.cell_start_.assign(1, 0);
        return Ok(std::move(index));
    }
    Box bounds = index.boxes_.front();
    for (const Box &box : index.boxes_) {
        for (usize axis = 0; axis < 2; ++axis) {
            bounds.lo[axis] = std::min(bounds.lo[axis], box.lo[axis]);
            bounds.hi[axis] = std::max(bounds.hi[axis], box.hi[axis]);
        }
    }
    const f64 extent = std::max(bounds.hi[0] - bounds.lo[0], bounds.hi[1] - bounds.lo[1]);
    index.origin_ = bounds.lo;
    index.cell_ = std::max(cell_size, extent / static_cast<f64>(MAX_CELLS_PER_AXIS));
    index.nx_ = std::clamp<i64>(static_cast<i64>(std::floor((bounds.hi[0] - bounds.lo[0]) / index.cell_)) + 1, 1,
                                MAX_CELLS_PER_AXIS);
    index.ny_ = std::clamp<i64>(static_cast<i64>(std::floor((bounds.hi[1] - bounds.lo[1]) / index.cell_)) + 1, 1,
                                MAX_CELLS_PER_AXIS);

    // Two passes: count each cell's items, then lay them out by the running sum.
    index.cell_start_.assign(static_cast<usize>(index.nx_ * index.ny_) + 1, 0);
    for (const Box &box : index.boxes_) {
        const auto [x0, x1, y0, y1] = index.cellRange(box);
        for (i64 y = y0; y <= y1; ++y) {
            for (i64 x = x0; x <= x1; ++x) {
                ++index.cell_start_[static_cast<usize>(y * index.nx_ + x) + 1];
            }
        }
    }
    for (usize c = 1; c < index.cell_start_.size(); ++c) {
        index.cell_start_[c] += index.cell_start_[c - 1];
    }
    index.cell_items_.resize(index.cell_start_.back());
    std::vector<u32> fill(index.cell_start_.begin(), index.cell_start_.end() - 1);
    for (u32 item = 0; item < index.boxes_.size(); ++item) {
        const auto [x0, x1, y0, y1] = index.cellRange(index.boxes_[item]);
        for (i64 y = y0; y <= y1; ++y) {
            for (i64 x = x0; x <= x1; ++x) {
                index.cell_items_[fill[static_cast<usize>(y * index.nx_ + x)]++] = item;
            }
        }
    }
    return Ok(std::move(index));
}

std::array<i64, 4> RegionIndex::cellRange(const Box &box) const {
    const auto cell = [&](f64 v, usize axis, i64 count) {
        const f64 at = std::floor((v - origin_[axis]) / cell_);
        return static_cast<i64>(std::clamp(at, 0.0, static_cast<f64>(count - 1)));
    };
    const f64 hi_x = origin_[0] + static_cast<f64>(nx_) * cell_;
    const f64 hi_y = origin_[1] + static_cast<f64>(ny_) * cell_;
    if (nx_ == 0 || box.hi[0] < origin_[0] || box.hi[1] < origin_[1] || box.lo[0] > hi_x || box.lo[1] > hi_y) {
        return {0, -1, 0, -1};
    }
    return {cell(box.lo[0], 0, nx_), cell(box.hi[0], 0, nx_), cell(box.lo[1], 1, ny_), cell(box.hi[1], 1, ny_)};
}

bool RegionIndex::insideRing(u32 ring, Point2 point) const {
    const u32 first = shapes_.ring_offsets[ring];
    const u32 last = shapes_.ring_offsets[ring + 1];
    bool inside = false;
    for (u32 k = first; k < last; ++k) {
        const u32 next = k + 1 < last ? k + 1 : first;
        inside ^= crosses(point, shapes_.ring_points[k], shapes_.ring_points[next]);
    }
    return inside;
}

bool RegionIndex::touchesRing(u32 ring, Point2 center, f64 radius) const {
    if (radius > 0.0) {
        const u32 first = shapes_.ring_offsets[ring];
        const u32 last = shapes_.ring_offsets[ring + 1];
        for (u32 k = first; k < last; ++k) {
            const u32 next = k + 1 < last ? k + 1 : first;
            if (segmentDistance(center, shapes_.ring_points[k], shapes_.ring_points[next]) <= radius) {
                return true;
            }
        }
    }
    return insideRing(ring, center);
}

bool RegionIndex::touches(Point2 center, f64 radius, const u8 *selected, i64 ignore) const {
    const Box query{{center[0] - radius, center[1] - radius}, {center[0] + radius, center[1] + radius}};
    const auto [x0, x1, y0, y1] = cellRange(query);
    // An item spanning several cells is met once per cell; testing it again changes nothing.
    for (i64 y = y0; y <= y1; ++y) {
        for (i64 x = x0; x <= x1; ++x) {
            const usize c = static_cast<usize>(y * nx_ + x);
            for (u32 at = cell_start_[c]; at < cell_start_[c + 1]; ++at) {
                const u32 item = cell_items_[at];
                const bool is_ring = item < ringCount();
                const u32 region = is_ring ? shapes_.ring_region[item] : shapes_.segment_region[item - ringCount()];
                if (static_cast<i64>(region) == ignore || (selected != nullptr && selected[region] == 0)) {
                    continue;
                }
                const Box &box = boxes_[item];
                if (query.hi[0] < box.lo[0] || query.lo[0] > box.hi[0] || query.hi[1] < box.lo[1] ||
                    query.lo[1] > box.hi[1]) {
                    continue;
                }
                if (is_ring) {
                    if (touchesRing(item, center, radius)) {
                        return true;
                    }
                    continue;
                }
                const u32 s = item - ringCount();
                if (segmentDistance(center, shapes_.segment_starts[s], shapes_.segment_ends[s]) <=
                    shapes_.segment_buffers[s] + radius) {
                    return true;
                }
            }
        }
    }
    return false;
}

bool RegionIndex::inside(Point2 point, u32 region) const {
    if (region >= shapes_.region_count) {
        return false;
    }
    for (u32 at = region_ring_start_[region]; at < region_ring_start_[region + 1]; ++at) {
        if (insideRing(region_rings_[at], point)) {
            return true;
        }
    }
    return false;
}

f64 RegionIndex::edgeDistance(Point2 point, u32 region) const {
    f64 nearest = std::numeric_limits<f64>::infinity();
    if (region >= shapes_.region_count) {
        return nearest;
    }
    for (u32 at = region_ring_start_[region]; at < region_ring_start_[region + 1]; ++at) {
        const u32 ring = region_rings_[at];
        const u32 first = shapes_.ring_offsets[ring];
        const u32 last = shapes_.ring_offsets[ring + 1];
        for (u32 k = first; k < last; ++k) {
            const u32 next = k + 1 < last ? k + 1 : first;
            nearest = std::min(nearest, segmentDistance(point, shapes_.ring_points[k], shapes_.ring_points[next]));
        }
    }
    return nearest;
}

Result<Unit, std::string> RegionIndex::validate() const {
    const usize items = boxes_.size();
    if (items != ringCount() + shapes_.segment_region.size()) {
        return Err("expected a box per ring and segment, got " + text(items));
    }
    if (cell_start_.size() != static_cast<usize>(nx_ * ny_) + 1 || cell_start_.back() != cell_items_.size()) {
        return Err("cell starts do not cover the cell items");
    }
    std::vector<u32> seen(items, 0);
    for (usize c = 0; c + 1 < cell_start_.size(); ++c) {
        if (cell_start_[c] > cell_start_[c + 1]) {
            return Err("cell " + text(c) + " starts after the next one");
        }
        const i64 x = static_cast<i64>(c) % nx_;
        const i64 y = static_cast<i64>(c) / nx_;
        for (u32 at = cell_start_[c]; at < cell_start_[c + 1]; ++at) {
            const u32 item = cell_items_[at];
            if (item >= items) {
                return Err("cell " + text(c) + " holds no shape's item");
            }
            const auto [x0, x1, y0, y1] = cellRange(boxes_[item]);
            if (x < x0 || x > x1 || y < y0 || y > y1) {
                return Err("item " + text(item) + " is in cell " + text(c) + ", which its box misses");
            }
            ++seen[item];
        }
    }
    for (u32 item = 0; item < items; ++item) {
        const auto [x0, x1, y0, y1] = cellRange(boxes_[item]);
        const u32 expected = static_cast<u32>(std::max<i64>(x1 - x0 + 1, 0) * std::max<i64>(y1 - y0 + 1, 0));
        if (seen[item] != expected) {
            return Err("item " + text(item) + " is in " + text(seen[item]) + " cells, its box covers " +
                       text(expected));
        }
    }
    if (region_ring_start_.size() != shapes_.region_count + 1 || region_ring_start_.back() != region_rings_.size() ||
        region_rings_.size() != ringCount()) {
        return Err("region rings do not list every ring once");
    }
    for (u32 region = 0; region < shapes_.region_count; ++region) {
        for (u32 at = region_ring_start_[region]; at < region_ring_start_[region + 1]; ++at) {
            if (shapes_.ring_region[region_rings_[at]] != region) {
                return Err("ring " + text(region_rings_[at]) + " is listed under region " + text(region));
            }
        }
    }
    return Ok(unit);
}

} // namespace pcg
} // namespace vernon

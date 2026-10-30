#include "scene/road_mesh.h"

#include "geometry/surface_mesh/mesh_attributes.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstring>

namespace vernon {
namespace {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
/// sRGB, converted to the linear vertex colors when a face is emitted.
using Color = Eigen::Vector3f;
namespace attributes = geometry::attributes;

constexpr f64 epsilon = 1e-6;
/// How far a road stands above the ground it is laid on, enough to clear the terrain between its samples.
constexpr f64 road_lift = 0.06;
/// Road triangles are split until no edge is longer, so they follow the drawn ground between the server's vertices: a
/// hill's curvature bows the ground by a sixth of a meter over the server's 8 m grid, but by a centimeter over this.
constexpr f64 surface_step_m = 2.0;
constexpr f64 kerb_rise = 0.12;
constexpr f64 kerb_width = 0.15;
/// A kerb's top stands this proud of the sidewalk it edges, so the two never fight over one plane.
constexpr f64 kerb_lip = 0.01;
constexpr f64 marking_lift = 0.02;
constexpr f64 marking_half = 0.06;
/// How far walls reach below the ground, so a road's sides never show a gap over it.
constexpr f64 skirt_depth = 0.3;
/// A deck's slab, from its top down to its underside.
constexpr f64 deck_slab = 0.5;
/// Railings stand this far in from a deck's edge.
constexpr f64 railing_inset = 0.2;
/// An abutment's face stands this far under its deck, and reaches this far below the ground.
constexpr f64 abutment_inset = 0.4;
constexpr f64 footing_depth = 1.0;
/// An edge is a retaining wall when the ground this far outside it lies this far below, and railed past the second.
constexpr f64 retaining_probe = 1.0;
constexpr f64 retaining_wall_m = 0.6;
constexpr f64 retaining_rail_m = 1.0;
/// Half a pier's thickness along its deck.
constexpr f64 pier_half = 0.4;
/// Centre dashes: this long, starting every period along the way.
constexpr f64 dash_m = 3.0;
constexpr f64 dash_period_m = 9.0;
constexpr f64 double_line_offset_m = 0.14;

/// The pastel towns of the Pokemon games: soft grey asphalt, warm paving, pale stone kerbs and bridges.
const std::array<Color, 4> carriageway_colors{Color(0.36F, 0.37F, 0.40F), Color(0.45F, 0.45F, 0.46F),
                                              Color(0.53F, 0.52F, 0.50F), Color(0.74F, 0.64F, 0.53F)};
const Color sidewalk_color(0.80F, 0.77F, 0.71F);
const Color kerb_color(0.88F, 0.87F, 0.84F);
const Color marking_color(0.94F, 0.94F, 0.91F);
const Color stone_color(0.84F, 0.81F, 0.76F);

f32 srgbToLinear(f32 c) { return c <= 0.04045F ? c / 12.92F : std::pow((c + 0.055F) / 1.055F, 2.4F); }

Vec2 leftOf(const Vec2 &d) { return {-d.y(), d.x()}; }

u32 surfaceSlot(RoadSurface surface) {
    switch (surface) {
    case RoadSurface::Shared:
    case RoadSurface::Sidewalk:
    case RoadSurface::Island:
        return road_paving_slot;
    case RoadSurface::Marking:
        return road_marking_slot;
    default:
        return road_asphalt_slot;
    }
}

const Color &surfaceColor(RoadSurface surface) {
    switch (surface) {
    case RoadSurface::Sidewalk:
    case RoadSurface::Island:
        return sidewalk_color;
    case RoadSurface::Marking:
        return marking_color;
    default:
        return carriageway_colors[static_cast<usize>(surface)];
    }
}

/// How far a surface stands above the road under it.
f64 surfaceRise(RoadSurface surface) {
    switch (surface) {
    case RoadSurface::Sidewalk:
    case RoadSurface::Island:
        return kerb_rise;
    case RoadSurface::Marking:
        return marking_lift;
    default:
        return 0.0;
    }
}

class PayloadReader {
public:
    explicit PayloadReader(std::string_view data) : data_(data) {}
    template <typename T> Option<T> read() {
        if (data_.size() - pos_ < sizeof(T)) {
            return none;
        }
        T value;
        std::memcpy(&value, data_.data() + pos_, sizeof(T));
        pos_ += sizeof(T);
        return value;
    }
    bool done() const { return pos_ == data_.size(); }

private:
    std::string_view data_;
    usize pos_{};
};

/// A list the server serializes, its i32 count and then its elements; none when cut short, negative or not finite.
template <typename T> Option<std::vector<T>> readList(PayloadReader &reader) {
    const auto count = reader.read<i32>();
    if (!count || *count < 0) {
        return none;
    }
    std::vector<T> values;
    values.reserve(static_cast<usize>(*count));
    for (i32 i = 0; i < *count; ++i) {
        const auto value = reader.read<T>();
        if (!value) {
            return none;
        }
        if constexpr (std::is_floating_point_v<T>) {
            if (!std::isfinite(*value)) {
                return none;
            }
        }
        values.push_back(*value);
    }
    return values;
}

} // namespace

Result<RoadShape, std::string> decodeRoad(std::string_view payload) {
    PayloadReader reader(payload);
    const auto version = reader.read<i32>();
    if (!version || *version != road_payload_version) {
        return Err(std::string("the road payload is not version ") + std::to_string(road_payload_version));
    }
    const auto ax = reader.read<f64>();
    const auto ay = reader.read<f64>();
    const auto az = reader.read<f64>();
    if (!ax || !ay || !az) {
        return Err(std::string("the road payload is cut short"));
    }
    const Vec3 anchor(*ax, *ay, *az);
    if (!anchor.allFinite() || std::abs(anchor.norm() - 1.0) > 1e-6) {
        return Err(std::string("the road's anchor is not a unit direction"));
    }
    const auto vertices = readList<f32>(reader);
    const auto triangles = readList<i32>(reader);
    const auto surfaces = readList<u8>(reader);
    const auto line_points = readList<f32>(reader);
    const auto line_sizes = readList<i32>(reader);
    const auto line_kinds = readList<u8>(reader);
    const auto line_alongs = readList<f32>(reader);
    if (!vertices || !triangles || !surfaces || !line_points || !line_sizes || !line_kinds || !line_alongs) {
        return Err(std::string("the road's lists are cut short or not finite"));
    }
    if (!reader.done()) {
        return Err(std::string("the road payload has trailing bytes"));
    }
    if (vertices->size() % 3 != 0 || triangles->size() % 3 != 0 || surfaces->size() * 3 != triangles->size()) {
        return Err(std::string("the road's vertices or triangles are not whole, or not a surface each"));
    }
    if (line_kinds->size() != line_sizes->size() || line_alongs->size() != line_sizes->size()) {
        return Err(std::string("the road's lines have not a kind and an along each"));
    }
    RoadShape shape;
    shape.anchor = anchor;
    for (usize i = 0; i < vertices->size(); i += 3) {
        shape.vertices.emplace_back((*vertices)[i], (*vertices)[i + 1], (*vertices)[i + 2]);
    }
    const usize vertex_count = shape.vertices.size();
    for (usize t = 0; t < surfaces->size(); ++t) {
        const u8 code = (*surfaces)[t];
        const u8 surface = code & static_cast<u8>(~road_deck_flag);
        if (surface > static_cast<u8>(RoadSurface::Marking)) {
            return Err(std::string("a road triangle has no such surface"));
        }
        RoadTriangle triangle;
        triangle.surface = static_cast<RoadSurface>(surface);
        triangle.deck = (code & road_deck_flag) != 0;
        for (usize k = 0; k < 3; ++k) {
            const i32 corner = (*triangles)[(3 * t) + k];
            if (corner < 0 || static_cast<usize>(corner) >= vertex_count) {
                return Err(std::string("a road triangle's corner is no vertex"));
            }
            triangle.corners[k] = static_cast<u32>(corner);
        }
        shape.triangles.push_back(triangle);
    }
    usize next = 0;
    for (usize l = 0; l < line_sizes->size(); ++l) {
        const i32 size = (*line_sizes)[l];
        const u8 code = (*line_kinds)[l];
        const u8 kind = code & static_cast<u8>(~road_raised_flag);
        if (size < 2 || kind > static_cast<u8>(RoadLineKind::Double)) {
            return Err(std::string("a road line is not two or more points of a known kind"));
        }
        if (line_points->size() - next < static_cast<usize>(size) * 3) {
            return Err(std::string("the road's line points are fewer than its lines hold"));
        }
        RoadLine line;
        line.kind = static_cast<RoadLineKind>(kind);
        line.raised = (code & road_raised_flag) != 0;
        line.along = (*line_alongs)[l];
        for (i32 i = 0; i < size; ++i, next += 3) {
            line.points.emplace_back((*line_points)[next], (*line_points)[next + 1], (*line_points)[next + 2]);
        }
        shape.lines.push_back(std::move(line));
    }
    if (next != line_points->size()) {
        return Err(std::string("the road's line points are more than its lines hold"));
    }
    return Ok(std::move(shape));
}

namespace {

/// The plane a road's points lie on; roads.py's `_tangent_basis` matches it.
Vec3 eastOf(const Vec3 &up) {
    Vec3 east = Vec3::UnitZ().cross(up);
    if (east.norm() < 1e-12) {
        east = Vec3::UnitX();
    }
    return east.normalized();
}

/// Per point of a polyline, the unit direction along it: a segment's at the ends, the mean of both inside.
std::vector<Vec2> directions(const std::vector<Vec2> &points) {
    const usize n = points.size();
    std::vector<Vec2> out(n, Vec2::UnitX());
    for (usize i = 0; i < n; ++i) {
        const Vec2 d = points[std::min(i + 1, n - 1)] - points[i > 0 ? i - 1 : 0];
        if (d.norm() > epsilon) {
            out[i] = d.normalized();
        }
    }
    return out;
}

} // namespace

RoadMeshBuilder::RoadMeshBuilder(RoadGround ground) : ground_(std::move(ground)) {
    const Vec3 up = ground_.origin.norm() > epsilon ? ground_.origin.normalized() : Vec3::UnitZ();
    const Vec3 east = eastOf(up);
    uv_plane_ = Plane{up, east, up.cross(east)};
}

Vec3 RoadMeshBuilder::point(const Plane &plane, const Vec2 &p, f64 height) const {
    const Vec3 dir = (plane.up + ((plane.east * p.x()) + (plane.north * p.y())) / ground_.radius).normalized();
    return (dir * (ground_.radius + height)) - ground_.origin;
}

f64 RoadMeshBuilder::groundAt(const Plane &plane, const Vec2 &p) const {
    return ground_.height((plane.up + ((plane.east * p.x()) + (plane.north * p.y())) / ground_.radius).normalized());
}

f64 RoadMeshBuilder::roadAt(const Plane &plane, const Vec2 &p, f64 grade) const {
    return std::max(groundAt(plane, p), grade) + road_lift;
}

void RoadMeshBuilder::add(const RoadShape &road) {
    const Vec3 up = road.anchor.normalized();
    const Vec3 east = eastOf(up);
    const Plane plane{up, east, up.cross(east)};
    for (const RoadTriangle &triangle : road.triangles) {
        const f64 rise = surfaceRise(triangle.surface);
        const bool walkable_deck = triangle.deck && triangle.surface != RoadSurface::Marking;
        const std::array<Vec3, 3> corner{road.vertices[triangle.corners[0]], road.vertices[triangle.corners[1]],
                                         road.vertices[triangle.corners[2]]};
        // Split uniformly into `n` per side, then the points on each edge snapped to that edge's own split, which
        // depends on the edge alone, so neighbours sharing it split it alike and leave no cracks.
        std::array<usize, 3> edge_steps{};
        for (usize e = 0; e < 3; ++e) {
            const f64 length = (corner[(e + 1) % 3].head<2>() - corner[e].head<2>()).norm();
            edge_steps[e] = std::max<usize>(1, static_cast<usize>(std::ceil(length / surface_step_m)));
        }
        const usize n = *std::max_element(edge_steps.begin(), edge_steps.end());
        const auto snap = [n](usize k, usize steps) {
            return std::round(static_cast<f64>(k) * static_cast<f64>(steps) / static_cast<f64>(n)) /
                   static_cast<f64>(steps);
        };
        const auto sample = [&](usize i, usize j) {
            // Barycentric weights of corners 1 and 2; corner 0 takes the rest.
            f64 b = static_cast<f64>(i) / static_cast<f64>(n);
            f64 c = static_cast<f64>(j) / static_cast<f64>(n);
            if (j == 0) {
                b = snap(i, edge_steps[0]);
            } else if (i == 0) {
                c = 1.0 - snap(n - j, edge_steps[2]);
            } else if (i + j == n) {
                c = snap(j, edge_steps[1]);
                b = 1.0 - c;
            }
            const Vec3 p = (corner[0] * (1.0 - b - c)) + (corner[1] * b) + (corner[2] * c);
            return std::pair<Vec2, f64>{p.head<2>(), roadAt(plane, p.head<2>(), p.z())};
        };
        std::vector<std::pair<Vec2, f64>> grid;
        const auto at = [n](usize i, usize j) { return (j * (n + 1)) - ((j * (j - 1)) / 2) + i; };
        for (usize j = 0; j <= n; ++j) {
            for (usize i = 0; i + j <= n; ++i) {
                grid.push_back(sample(i, j));
            }
        }
        const auto emit = [&](usize a, usize b, usize c) {
            // Snapping collapses some of the triangles along an edge split coarser than the triangle.
            const Vec2 ab = grid[b].first - grid[a].first;
            const Vec2 ac = grid[c].first - grid[a].first;
            if (std::abs((ab.x() * ac.y()) - (ab.y() * ac.x())) < epsilon) {
                return;
            }
            std::vector<Vec3> top;
            std::vector<Vec3> under;
            for (const usize k : {a, b, c}) {
                top.push_back(point(plane, grid[k].first, grid[k].second + rise));
                under.push_back(point(plane, grid[k].first, grid[k].second - deck_slab));
            }
            if (walkable_deck) {
                decks_.push_back({top[0] + ground_.origin, top[1] + ground_.origin, top[2] + ground_.origin});
                face(std::move(under), -plane.up, stone_color, road_kerb_slot);
            }
            face(std::move(top), plane.up, surfaceColor(triangle.surface), surfaceSlot(triangle.surface));
        };
        for (usize j = 0; j < n; ++j) {
            for (usize i = 0; i + j < n; ++i) {
                emit(at(i, j), at(i + 1, j), at(i, j + 1));
                if (i + j + 1 < n) {
                    emit(at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
                }
            }
        }
    }
    for (const RoadLine &road_line : road.lines) {
        line(plane, road_line);
    }
}

void RoadMeshBuilder::line(const Plane &plane, const RoadLine &road_line) {
    const usize n = road_line.points.size();
    std::vector<Vec2> base(n);
    std::vector<f64> road(n);
    for (usize i = 0; i < n; ++i) {
        base[i] = road_line.points[i].head<2>();
        road[i] = roadAt(plane, base[i], road_line.points[i].z());
    }
    const std::vector<Vec2> along = directions(base);
    const f64 rise = road_line.raised ? kerb_rise : 0.0;
    const auto offset = [&](f64 distance) {
        std::vector<Vec2> out(n);
        for (usize i = 0; i < n; ++i) {
            out[i] = base[i] + (leftOf(along[i]) * distance);
        }
        return out;
    };
    const auto groundUnder = [&](const std::vector<Vec2> &points, f64 depth) {
        std::vector<f64> out(points.size());
        for (usize i = 0; i < points.size(); ++i) {
            out[i] = groundAt(plane, points[i]) - depth;
        }
        return out;
    };
    const auto shifted = [](std::vector<f64> values, f64 by) {
        for (f64 &value : values) {
            value += by;
        }
        return values;
    };
    switch (road_line.kind) {
    case RoadLineKind::Kerb: {
        // The kerb's face toward the carriageway, its top stone, and the stone's back, which a green island's grass
        // meets below it. The back stops just under the road: on a deck the ground lies far below, and a back
        // reaching down to it would wall the bridge in.
        const std::vector<Vec2> inner = offset(kerb_width);
        const std::vector<f64> top = shifted(road, kerb_rise + kerb_lip);
        wall(plane, base, top, shifted(road, -0.02), kerb_color, road_kerb_slot);
        for (usize i = 0; i + 1 < n; ++i) {
            face({point(plane, base[i], top[i]), point(plane, base[i + 1], top[i + 1]),
                  point(plane, inner[i + 1], top[i + 1]), point(plane, inner[i], top[i])},
                 plane.up, kerb_color, road_kerb_slot);
        }
        std::vector<Vec2> back(inner.rbegin(), inner.rend());
        std::vector<f64> back_top(top.rbegin(), top.rend());
        std::vector<f64> back_bottom = groundUnder(back, skirt_depth);
        for (usize i = 0; i < n; ++i) {
            back_bottom[i] = std::max(back_bottom[i], road[n - 1 - i] - skirt_depth);
        }
        wall(plane, back, back_top, back_bottom, kerb_color, road_kerb_slot);
        break;
    }
    case RoadLineKind::Edge: {
        // The ground is sampled outside the edge too: beside a ramp whose bank stops short of it, the edge is a
        // retaining wall down to the ground beyond, stone when tall and railed where one could fall from it.
        const std::vector<f64> top = shifted(road, rise);
        std::vector<f64> bottom = groundUnder(base, skirt_depth);
        const std::vector<f64> beyond = groundUnder(offset(-retaining_probe), skirt_depth);
        f64 tallest = 0.0;
        for (usize i = 0; i < n; ++i) {
            bottom[i] = std::min(bottom[i], beyond[i]);
            tallest = std::max(tallest, top[i] - bottom[i] - skirt_depth);
        }
        const bool retaining = tallest > retaining_wall_m;
        wall(plane, base, top, bottom, retaining ? stone_color : (rise > 0.0 ? sidewalk_color : kerb_color),
             rise > 0.0 && !retaining ? road_paving_slot : road_kerb_slot);
        const std::vector<Vec2> rail = offset(railing_inset);
        for (usize i = 0; i + 1 < n; ++i) {
            const bool drop = top[i] - bottom[i] - skirt_depth > retaining_rail_m &&
                              top[i + 1] - bottom[i + 1] - skirt_depth > retaining_rail_m;
            const Vec3 from = point(plane, rail[i], top[i]);
            const Vec3 to = point(plane, rail[i + 1], top[i + 1]);
            if (drop && (to - from).norm() > epsilon) {
                railings_.push_back({from, to, (0.5 * (from + to) + ground_.origin).normalized()});
            }
        }
        break;
    }
    case RoadLineKind::DeckEdge: {
        const std::vector<f64> top = shifted(road, rise);
        wall(plane, base, top, shifted(road, -deck_slab), stone_color, road_kerb_slot);
        const std::vector<Vec2> rail = offset(railing_inset);
        for (usize i = 0; i + 1 < n; ++i) {
            const Vec3 from = point(plane, rail[i], top[i]);
            const Vec3 to = point(plane, rail[i + 1], top[i + 1]);
            if ((to - from).norm() > epsilon) {
                railings_.push_back({from, to, (0.5 * (from + to) + ground_.origin).normalized()});
            }
        }
        break;
    }
    case RoadLineKind::Abutment: {
        // A stone face under the deck's end, holding the bank the ramp stands on; it faces under the deck.
        std::vector<Vec2> face_line = offset(abutment_inset);
        std::reverse(face_line.begin(), face_line.end());
        std::vector<f64> top = shifted(road, -deck_slab);
        std::reverse(top.begin(), top.end());
        std::vector<f64> bottom = groundUnder(face_line, footing_depth);
        for (usize i = 0; i < n; ++i) {
            bottom[i] = std::min(bottom[i], top[i]);
        }
        wall(plane, face_line, top, bottom, stone_color, road_kerb_slot);
        break;
    }
    case RoadLineKind::Pier: {
        const Vec2 a = base.front();
        const Vec2 b = base.back();
        if ((b - a).norm() < epsilon) {
            break;
        }
        const Vec2 thick = leftOf((b - a).normalized()) * pier_half;
        // Counterclockwise, so each side's right faces out.
        const std::vector<Vec2> loop{a - thick, b - thick, b + thick, a + thick, a - thick};
        const f64 top = std::min(road.front(), road.back()) - deck_slab;
        std::vector<f64> tops(loop.size(), top);
        std::vector<f64> bottom = groundUnder(loop, footing_depth);
        for (f64 &value : bottom) {
            value = std::min(value, top);
        }
        wall(plane, loop, tops, bottom, stone_color, road_kerb_slot);
        break;
    }
    case RoadLineKind::Dashed: {
        f64 at = road_line.along;
        for (usize i = 0; i + 1 < n; ++i) {
            const f64 length = (base[i + 1] - base[i]).norm();
            const f64 end = at + length;
            if (length > epsilon) {
                for (f64 start = std::floor(at / dash_period_m) * dash_period_m; start < end; start += dash_period_m) {
                    const f64 a = (std::max(start, at) - at) / length;
                    const f64 b = (std::min(start + dash_m, end) - at) / length;
                    if ((b - a) * length > 0.05) {
                        stripe(plane, base[i] + ((base[i + 1] - base[i]) * a), base[i] + ((base[i + 1] - base[i]) * b),
                               road[i] + ((road[i + 1] - road[i]) * a), road[i] + ((road[i + 1] - road[i]) * b),
                               marking_half);
                    }
                }
            }
            at = end;
        }
        break;
    }
    case RoadLineKind::Double:
        for (usize i = 0; i + 1 < n; ++i) {
            const Vec2 side = leftOf((base[i + 1] - base[i]).normalized());
            for (const f64 s : {-double_line_offset_m, double_line_offset_m}) {
                stripe(plane, base[i] + (side * s), base[i + 1] + (side * s), road[i], road[i + 1], marking_half);
            }
        }
        break;
    }
}

void RoadMeshBuilder::wall(const Plane &plane, const std::vector<Vec2> &base, const std::vector<f64> &top,
                           const std::vector<f64> &bottom, const Color &color, u32 slot) {
    for (usize i = 0; i + 1 < base.size(); ++i) {
        const usize j = i + 1;
        const Vec2 d = base[j] - base[i];
        if (d.norm() < epsilon || (top[i] - bottom[i] < epsilon && top[j] - bottom[j] < epsilon)) {
            continue;
        }
        const Vec2 right(d.y(), -d.x());
        const Vec3 facing = (plane.east * right.x()) + (plane.north * right.y());
        face({point(plane, base[i], top[i]), point(plane, base[j], top[j]), point(plane, base[j], bottom[j]),
              point(plane, base[i], bottom[i])},
             facing, color, slot);
    }
}

void RoadMeshBuilder::stripe(const Plane &plane, const Vec2 &a, const Vec2 &b, f64 za, f64 zb, f64 half) {
    const Vec2 d = b - a;
    if (d.norm() < epsilon) {
        return;
    }
    const Vec2 side = leftOf(d.normalized()) * half;
    face({point(plane, a - side, za + marking_lift), point(plane, b - side, zb + marking_lift),
          point(plane, b + side, zb + marking_lift), point(plane, a + side, za + marking_lift)},
         plane.up, marking_color, road_marking_slot);
}

void RoadMeshBuilder::face(std::vector<Vec3> corners, const Vec3 &facing, const Color &color, u32 slot) {
    Vec3 normal = Vec3::Zero();
    for (usize i = 0; i < corners.size(); ++i) {
        const Vec3 &a = corners[i];
        const Vec3 &b = corners[(i + 1) % corners.size()];
        normal += Vec3((a.y() - b.y()) * (a.z() + b.z()), (a.z() - b.z()) * (a.x() + b.x()),
                       (a.x() - b.x()) * (a.y() + b.y()));
    }
    if (normal.norm() < epsilon * epsilon) {
        return;
    }
    if (normal.dot(facing) < 0.0) {
        std::reverse(corners.begin(), corners.end());
        normal = -normal;
    }
    normal.normalize();
    const f64 scale = 1.0 / road_slot_meters[slot];
    // Uvs lie on the tile's tangent plane, so every road on it continues the others' texture; walls take the
    // direction along them for u.
    Vec3 u_axis = uv_plane_.east;
    Vec3 v_axis = uv_plane_.north;
    if (std::abs(normal.dot(uv_plane_.up)) < 0.5) {
        u_axis = uv_plane_.up.cross(normal).normalized();
        v_axis = uv_plane_.up;
    }
    const Eigen::Vector3f linear(srgbToLinear(color.x()), srgbToLinear(color.y()), srgbToLinear(color.z()));
    sizes_.push_back(static_cast<u32>(corners.size()));
    slots_.push_back(slot);
    for (const Vec3 &p : corners) {
        corners_.emplace_back(static_cast<u32>(positions_.size()));
        positions_.push_back(p.cast<f32>());
        normals_.push_back(normal.cast<f32>());
        uvs_.emplace_back(static_cast<f32>(p.dot(u_axis) * scale), static_cast<f32>(p.dot(v_axis) * scale));
        colors_.emplace_back(linear.x(), linear.y(), linear.z(), 1.0F);
    }
}

Result<geometry::SurfaceMesh, std::string> RoadMeshBuilder::finish() && {
    if (sizes_.empty()) {
        return Err(std::string("no road grew a face"));
    }
    auto built = geometry::SurfaceMesh::fromPolygons(std::move(positions_), sizes_, corners_);
    if (!built) {
        return Err(std::move(built).unwrap_err());
    }
    geometry::SurfaceMesh mesh = std::move(built).unwrap();
    geometry::MeshAttributes &columns = mesh.attributes();
    columns.writable(attributes::normal).expect("a fresh mesh has no normals").get() = std::move(normals_);
    columns.writable(attributes::uv0).expect("a fresh mesh has no uv0").get() = std::move(uvs_);
    columns.writable(attributes::color0).expect("a fresh mesh has no colors").get() = std::move(colors_);
    columns.writable(attributes::material_slot).expect("a fresh mesh has no slots").get() = std::move(slots_);
    geometry::setMaterialSlotNames(columns, std::vector<std::string>(road_slot_names.begin(), road_slot_names.end()))
        .expect("a fresh mesh has no slot names");
    return Ok(std::move(mesh));
}

} // namespace vernon

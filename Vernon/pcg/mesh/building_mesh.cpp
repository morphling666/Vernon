#include "pcg/mesh/building_mesh.h"

#include "geometry/surface_mesh/mesh_attributes.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>

namespace vernon {
namespace pcg {
namespace {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
/// sRGB, converted to the linear vertex colors when a face is emitted.
using Color = Eigen::Vector3f;
namespace attributes = geometry::attributes;

constexpr f64 pi = 3.14159265358979323846;
constexpr u8 no_front = 255;
/// Grammar shapes thinner than this are dropped rather than emitted as slivers.
constexpr f64 epsilon = 1e-4;
constexpr f64 sunk = 0.01;

/// A footprint is roofed as its bounding rectangle, pitched, only when it fills this share of it.
constexpr f64 pitched_rectangularity = 0.9;

u64 mix64(u64 state) {
    state = (state ^ (state >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    state = (state ^ (state >> 27U)) * 0x94d049bb133111ebULL;
    return state ^ (state >> 31U);
}

/// The grammar's choices, drawn in a fixed order from the building's seed so a building always grows the same.
class Rng {
public:
    explicit Rng(u64 seed) : state_(mix64(seed ^ 0x6275696c64ULL)) {}
    f64 next() {
        state_ = mix64(state_ + 0x9e3779b97f4a7c15ULL);
        return static_cast<f64>(state_ >> 11U) * 0x1.0p-53;
    }
    f64 range(f64 low, f64 high) { return low + ((high - low) * next()); }
    bool chance(f64 p) { return next() < p; }
    template <typename T, usize N> const T &pick(const std::array<T, N> &items) {
        return items[std::min(static_cast<usize>(next() * N), N - 1)];
    }

private:
    u64 state_;
};

f32 srgbToLinear(f32 c) { return c <= 0.04045F ? c / 12.92F : std::pow((c + 0.055F) / 1.055F, 2.4F); }

f64 cross(const Vec2 &a, const Vec2 &b) { return (a.x() * b.y()) - (a.y() * b.x()); }

f64 signedArea(const std::vector<Vec2> &ring) {
    f64 area = 0.0;
    for (usize i = 0; i < ring.size(); ++i) {
        area += cross(ring[i], ring[(i + 1) % ring.size()]);
    }
    return 0.5 * area;
}

/// The outward normal of a counterclockwise ring's edge along `d`: its interior lies to the left.
Vec2 outward(const Vec2 &d) { return Vec2(d.y(), -d.x()).normalized(); }
Vec2 left(const Vec2 &d) { return Vec2(-d.y(), d.x()); }

/// The grammar's (x, y, z) frame is a cyclic permutation of the site's (z, x, y), so windings and handedness survive
/// it.
Vec3 toSite(const Vec3 &p) { return {p.y(), p.z(), p.x()}; }

bool contains(const std::vector<Vec2> &ring, const Vec2 &p) {
    bool inside = false;
    for (usize i = 0, j = ring.size() - 1; i < ring.size(); j = i++) {
        if (((ring[i].y() > p.y()) != (ring[j].y() > p.y())) &&
            (p.x() <
             ((ring[j].x() - ring[i].x()) * (p.y() - ring[i].y()) / (ring[j].y() - ring[i].y())) + ring[i].x())) {
            inside = !inside;
        }
    }
    return inside;
}

/// `ring` moved `distance` outward (inward when negative), each corner along its mitre, which is capped at three times
/// the distance so a sharp corner does not spike.
std::vector<Vec2> offsetRing(const std::vector<Vec2> &ring, f64 distance) {
    std::vector<Vec2> moved(ring.size());
    for (usize i = 0; i < ring.size(); ++i) {
        const Vec2 &prev = ring[(i + ring.size() - 1) % ring.size()];
        const Vec2 &next = ring[(i + 1) % ring.size()];
        const Vec2 n0 = outward(ring[i] - prev);
        const Vec2 n1 = outward(next - ring[i]);
        Vec2 mitre = (n0 + n1) / std::max(1.0 + n0.dot(n1), epsilon);
        if (mitre.norm() > 3.0) {
            mitre *= 3.0 / mitre.norm();
        }
        moved[i] = ring[i] + (mitre * distance);
    }
    return moved;
}

/// Whether `moved` is `ring` offset without folding over: every edge keeps its direction.
bool keepsShape(const std::vector<Vec2> &ring, const std::vector<Vec2> &moved) {
    for (usize i = 0; i < ring.size(); ++i) {
        const usize j = (i + 1) % ring.size();
        if ((ring[j] - ring[i]).dot(moved[j] - moved[i]) <= 0.0) {
            return false;
        }
    }
    return signedArea(moved) > 0.0;
}

/// The smallest rectangle around `ring` with a side along one of its edges (rotating calipers on a polygon's edges):
/// its center, unit long axis and half extents along it and across.
struct Rect {
    Vec2 center = Vec2::Zero();
    Vec2 axis = Vec2::UnitX();
    f64 half_long{};
    f64 half_short{};

    Vec2 across() const { return left(axis); }
    Vec2 at(f64 along, f64 side) const { return center + (axis * along) + (across() * side); }
    /// Counterclockwise from the corner behind and to the right.
    std::vector<Vec2> corners() const {
        return {at(-half_long, -half_short), at(half_long, -half_short), at(half_long, half_short),
                at(-half_long, half_short)};
    }
};

constexpr usize max_wings = 6;
/// Edges this far off an axis still snap onto it.
constexpr f64 orthogonal_tolerance = 10.0 * pi / 180.0;

/// An orthogonal footprint's ring with its edges snapped onto the axes, so walls meet the wings' roofs, and up to
/// `max_wings` overlapping rectangles covering it, each the largest through a cell no earlier wing covers.
/// Each wing roofs on its own and their roofs interpenetrate where wings meet, as a real house's cross gables do.
struct WingSplit {
    std::vector<Vec2> ring;
    std::vector<Rect> wings;
};

Option<WingSplit> splitIntoWings(const std::vector<Vec2> &ring, const Rect &frame) {
    const Vec2 u = frame.axis;
    const Vec2 v = frame.across();
    std::vector<Vec2> q;
    q.reserve(ring.size());
    for (const Vec2 &p : ring) {
        q.emplace_back((p - frame.center).dot(u), (p - frame.center).dot(v));
    }
    // An orthogonal footprint alternates edges along u and along v; each takes the mean of its ends' other coordinate.
    const usize n = q.size();
    std::vector<bool> along_u(n);
    for (usize i = 0; i < n; ++i) {
        const Vec2 d = q[(i + 1) % n] - q[i];
        const f64 angle = std::atan2(std::abs(d.y()), std::abs(d.x()));
        if (angle > orthogonal_tolerance && angle < (0.5 * pi) - orthogonal_tolerance) {
            return none;
        }
        along_u[i] = angle <= orthogonal_tolerance;
    }
    for (usize i = 0; i < n; ++i) {
        if (along_u[i] == along_u[(i + 1) % n]) {
            return none;
        }
    }
    for (usize i = 0; i < n; ++i) {
        const usize j = (i + 1) % n;
        if (along_u[i]) {
            const f64 y = 0.5 * (q[i].y() + q[j].y());
            q[i].y() = y;
            q[j].y() = y;
        }
    }
    for (usize i = 0; i < n; ++i) {
        const usize j = (i + 1) % n;
        if (!along_u[i]) {
            const f64 x = 0.5 * (q[i].x() + q[j].x());
            q[i].x() = x;
            q[j].x() = x;
        }
    }
    std::vector<f64> xs;
    std::vector<f64> ys;
    for (const Vec2 &p : q) {
        xs.push_back(p.x());
        ys.push_back(p.y());
    }
    const auto unique = [](std::vector<f64> &values) {
        std::sort(values.begin(), values.end());
        values.erase(std::unique(values.begin(), values.end(), [](f64 a, f64 b) { return b - a < 0.05; }),
                     values.end());
    };
    unique(xs);
    unique(ys);
    const usize nx = xs.size() - 1;
    const usize ny = ys.size() - 1;
    if (nx == 0 || ny == 0) {
        return none;
    }
    std::vector<u8> inside(nx * ny);
    for (usize i = 0; i < nx; ++i) {
        for (usize j = 0; j < ny; ++j) {
            inside[(j * nx) + i] = contains(q, Vec2(0.5 * (xs[i] + xs[i + 1]), 0.5 * (ys[j] + ys[j + 1]))) ? 1 : 0;
        }
    }
    const auto all_inside = [&](usize i0, usize i1, usize j0, usize j1) {
        for (usize j = j0; j <= j1; ++j) {
            for (usize i = i0; i <= i1; ++i) {
                if (inside[(j * nx) + i] == 0) {
                    return false;
                }
            }
        }
        return true;
    };
    std::vector<u8> covered(nx * ny);
    WingSplit split;
    for (usize cell = 0; cell < nx * ny; ++cell) {
        if (inside[cell] == 0 || covered[cell] != 0) {
            continue;
        }
        if (split.wings.size() == max_wings) {
            return none;
        }
        const usize ci = cell % nx;
        const usize cj = cell / nx;
        f64 best_area = -1.0;
        std::array<usize, 4> best{};
        for (usize i0 = 0; i0 <= ci; ++i0) {
            for (usize i1 = ci; i1 < nx; ++i1) {
                for (usize j0 = 0; j0 <= cj; ++j0) {
                    for (usize j1 = cj; j1 < ny; ++j1) {
                        const f64 area = (xs[i1 + 1] - xs[i0]) * (ys[j1 + 1] - ys[j0]);
                        if (area > best_area && all_inside(i0, i1, j0, j1)) {
                            best_area = area;
                            best = {i0, i1, j0, j1};
                        }
                    }
                }
            }
        }
        for (usize j = best[2]; j <= best[3]; ++j) {
            for (usize i = best[0]; i <= best[1]; ++i) {
                covered[(j * nx) + i] = 1;
            }
        }
        const f64 x0 = xs[best[0]];
        const f64 x1 = xs[best[1] + 1];
        const f64 y0 = ys[best[2]];
        const f64 y1 = ys[best[3] + 1];
        const Vec2 center = frame.center + (u * (0.5 * (x0 + x1))) + (v * (0.5 * (y0 + y1)));
        if (x1 - x0 >= y1 - y0) {
            split.wings.push_back({center, u, 0.5 * (x1 - x0), 0.5 * (y1 - y0)});
        } else {
            split.wings.push_back({center, v, 0.5 * (y1 - y0), 0.5 * (x1 - x0)});
        }
    }
    for (const Vec2 &p : q) {
        split.ring.push_back(frame.center + (u * p.x()) + (v * p.y()));
    }
    return split;
}

Rect boundingRect(const std::vector<Vec2> &ring) {
    Rect best;
    f64 best_area = std::numeric_limits<f64>::infinity();
    for (usize i = 0; i < ring.size(); ++i) {
        const Vec2 d = ring[(i + 1) % ring.size()] - ring[i];
        if (d.norm() < epsilon) {
            continue;
        }
        const Vec2 u = d.normalized();
        const Vec2 v = left(u);
        f64 u0 = std::numeric_limits<f64>::infinity();
        f64 u1 = -u0;
        f64 v0 = u0;
        f64 v1 = -u0;
        for (const Vec2 &p : ring) {
            u0 = std::min(u0, p.dot(u));
            u1 = std::max(u1, p.dot(u));
            v0 = std::min(v0, p.dot(v));
            v1 = std::max(v1, p.dot(v));
        }
        const f64 area = (u1 - u0) * (v1 - v0);
        if (area < best_area) {
            best_area = area;
            const Vec2 center = (u * (0.5 * (u0 + u1))) + (v * (0.5 * (v0 + v1)));
            if (u1 - u0 >= v1 - v0) {
                best = Rect{center, u, 0.5 * (u1 - u0), 0.5 * (v1 - v0)};
            } else {
                best = Rect{center, v, 0.5 * (v1 - v0), 0.5 * (u1 - u0)};
            }
        }
    }
    return best;
}

/// Polygons in the building's frame (x along the heading, y to its left, z up), each counterclockwise seen from the
/// side it faces, kept apart so every face is flat shaded.
class MeshBuilder {
public:
    /// Emits `points` facing `facing`, reversing them when they wind the other way; a polygon without area is dropped.
    void face(std::vector<Vec3> points, const Vec3 &facing, const Color &color, u32 slot = building_matte_slot) {
        Vec3 normal = newell(points);
        if (normal.norm() < epsilon * epsilon) {
            return;
        }
        if (normal.dot(facing) < 0.0) {
            std::reverse(points.begin(), points.end());
            normal = -normal;
        }
        normal.normalize();
        emit(points, std::vector<Vec3>(points.size(), normal), normal, color, slot, {});
    }

    /// A window pane `a`, `b`, `c`, `d` facing `facing` in `building_window_slot`, with uvs `uvs` at its corners.
    void pane(const std::array<Vec3, 4> &corners, const std::array<Vec2, 4> &uvs, const Vec3 &facing,
              const Color &color) {
        std::vector<Vec3> points(corners.begin(), corners.end());
        std::vector<Vec2> coords(uvs.begin(), uvs.end());
        Vec3 normal = newell(points);
        if (normal.norm() < epsilon * epsilon) {
            return;
        }
        if (normal.dot(facing) < 0.0) {
            std::reverse(points.begin(), points.end());
            std::reverse(coords.begin(), coords.end());
            normal = -normal;
        }
        normal.normalize();
        emit(points, std::vector<Vec3>(points.size(), normal), normal, color, building_window_slot, coords);
    }

    /// A wall strip from `a` to `b` and `z0` to `z1` shaded with normals `na` at `a` and `nb` at `b`, so it curves
    /// between them: a rounded corner.
    void strip(const Vec2 &a, const Vec2 &b, const Vec2 &na, const Vec2 &nb, f64 z0, f64 z1, const Color &color) {
        if (z1 - z0 < epsilon) {
            return;
        }
        std::vector<Vec3> points{at(a, z0), at(b, z0), at(b, z1), at(a, z1)};
        std::vector<Vec3> normals{at(na, 0.0), at(nb, 0.0), at(nb, 0.0), at(na, 0.0)};
        Vec3 normal = newell(points);
        if (normal.norm() < epsilon * epsilon) {
            return;
        }
        if (normal.dot(at(na + nb, 0.0)) < 0.0) {
            std::reverse(points.begin(), points.end());
            std::reverse(normals.begin(), normals.end());
            normal = -normal;
        }
        emit(points, normals, normal.normalized(), color, building_plaster_slot, {});
    }

    /// Darkening of a vertex at a point with the face's normal, baked into its color as ambient occlusion.
    void setOcclusion(std::function<f32(const Vec3 &, const Vec3 &)> occlusion) { occlusion_ = std::move(occlusion); }

    void quad(const Vec3 &a, const Vec3 &b, const Vec3 &c, const Vec3 &d, const Vec3 &facing, const Color &color,
              u32 slot = building_matte_slot) {
        face({a, b, c, d}, facing, color, slot);
    }

    /// The walls of `ring` from `z0` to `z1`, facing out, or in when `inward`; with its top and bottom when asked.
    void prism(const std::vector<Vec2> &ring, f64 z0, f64 z1, const Color &color, bool top, bool bottom,
               bool inward = false, u32 slot = building_matte_slot) {
        if (z1 - z0 < epsilon) {
            return;
        }
        for (usize i = 0; i < ring.size(); ++i) {
            const Vec2 &a = ring[i];
            const Vec2 &b = ring[(i + 1) % ring.size()];
            if ((b - a).norm() < epsilon) {
                continue;
            }
            const Vec2 n = outward(b - a) * (inward ? -1.0 : 1.0);
            quad(at(a, z0), at(b, z0), at(b, z1), at(a, z1), Vec3(n.x(), n.y(), 0.0), color, slot);
        }
        if (top) {
            face(lift(ring, z1), Vec3::UnitZ(), color, slot);
        }
        if (bottom) {
            face(lift(ring, z0), -Vec3::UnitZ(), color, slot);
        }
    }

    /// A box along unit `axis` around `center`, `half_along` and `half_across` from it, from `z0` to `z1`.
    void box(const Vec2 &center, const Vec2 &axis, f64 half_along, f64 half_across, f64 z0, f64 z1, const Color &color,
             u32 slot = building_matte_slot) {
        if (half_along < epsilon || half_across < epsilon) {
            return;
        }
        const Rect rect{center, axis, half_along, half_across};
        prism(rect.corners(), z0, z1, color, true, true, false, slot);
    }

    /// A convex `profile` of (side, up) offsets swept along the line from `a` to `b` and capped at both ends: up is
    /// `up` squared to the line and side is the line cross up. The face swept from the profile edge from point i takes
    /// `colors[i]`, the caps `colors[0]`.
    void sweep(const Vec3 &a, const Vec3 &b, const Vec3 &up, const std::vector<Vec2> &profile,
               const std::vector<Color> &colors, u32 slot = building_matte_slot) {
        if ((b - a).norm() < epsilon) {
            return;
        }
        const Vec3 dir = (b - a).normalized();
        const Vec3 side = dir.cross(up).normalized();
        const Vec3 lift = side.cross(dir);
        Vec2 middle = Vec2::Zero();
        for (const Vec2 &q : profile) {
            middle += q;
        }
        middle /= static_cast<f64>(profile.size());
        const auto section = [&](const Vec3 &origin) {
            std::vector<Vec3> points;
            points.reserve(profile.size());
            for (const Vec2 &q : profile) {
                points.push_back(origin + (side * q.x()) + (lift * q.y()));
            }
            return points;
        };
        const std::vector<Vec3> start = section(a);
        const std::vector<Vec3> end = section(b);
        for (usize i = 0; i < profile.size(); ++i) {
            const usize j = (i + 1) % profile.size();
            const Vec2 out = (0.5 * (profile[i] + profile[j])) - middle;
            quad(start[i], end[i], end[j], start[j], (side * out.x()) + (lift * out.y()), colors[i % colors.size()],
                 slot);
        }
        face(start, -dir, colors[0], slot);
        face(end, dir, colors[0], slot);
    }

    static Vec3 at(const Vec2 &p, f64 z) { return {p.x(), p.y(), z}; }

    Result<geometry::SurfaceMesh, std::string> finish() && {
        if (sizes_.empty()) {
            return Err(std::string("the building grew no faces"));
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
        geometry::setMaterialSlotNames(columns,
                                       std::vector<std::string>(building_slot_names.begin(), building_slot_names.end()))
            .expect("a fresh mesh has no slot names");
        return Ok(std::move(mesh));
    }

private:
    /// Newell's normal of a polygon, its length twice the polygon's area.
    static Vec3 newell(const std::vector<Vec3> &points) {
        Vec3 normal = Vec3::Zero();
        for (usize i = 0; i < points.size(); ++i) {
            const Vec3 &a = points[i];
            const Vec3 &b = points[(i + 1) % points.size()];
            normal += Vec3((a.y() - b.y()) * (a.z() + b.z()), (a.z() - b.z()) * (a.x() + b.x()),
                           (a.x() - b.x()) * (a.y() + b.y()));
        }
        return normal;
    }

    /// `points`, counterclockwise around `normal`, shaded with `normals`, with `uvs` or else the slot's own.
    void emit(const std::vector<Vec3> &points, const std::vector<Vec3> &normals, const Vec3 &normal, const Color &color,
              u32 slot, const std::vector<Vec2> &uvs) {
        // Uvs are the building frame's coordinates along the face's level direction and up its slope, over the
        // slot's texture size: faces in one plane, such as a wall's grid cells, continue each other's texture, and
        // a texture's v runs up walls and roofs, so roof tiles lap down the slope.
        Vec3 u_axis = Vec3::UnitZ().cross(normal);
        if (u_axis.norm() < 0.1) {
            u_axis = Vec3::UnitX();
        }
        u_axis.normalize();
        const Vec3 v_axis = normal.cross(u_axis);
        const f64 scale = 1.0 / building_slot_meters[slot];
        const Eigen::Vector3f linear(srgbToLinear(color.x()), srgbToLinear(color.y()), srgbToLinear(color.z()));
        sizes_.push_back(static_cast<u32>(points.size()));
        slots_.push_back(slot);
        for (usize i = 0; i < points.size(); ++i) {
            const Vec3 &p = points[i];
            corners_.emplace_back(static_cast<u32>(positions_.size()));
            positions_.push_back(siteFrame(p));
            normals_.push_back(siteFrame(normals[i]));
            if (uvs.empty()) {
                uvs_.emplace_back(static_cast<f32>(p.dot(u_axis) * scale), static_cast<f32>(p.dot(v_axis) * scale));
            } else {
                uvs_.push_back(uvs[i].cast<f32>());
            }
            const f32 light = occlusion_ ? occlusion_(p, normals[i]) : 1.0F;
            colors_.emplace_back(linear.x() * light, linear.y() * light, linear.z() * light, 1.0F);
        }
    }

    static std::vector<Vec3> lift(const std::vector<Vec2> &ring, f64 z) {
        std::vector<Vec3> points;
        points.reserve(ring.size());
        for (const Vec2 &p : ring) {
            points.push_back(at(p, z));
        }
        return points;
    }
    static Eigen::Vector3f siteFrame(const Vec3 &p) { return toSite(p).cast<f32>(); }

    std::vector<Eigen::Vector3f> positions_;
    std::vector<u32> sizes_;
    std::vector<geometry::PointIndex> corners_;
    std::vector<Eigen::Vector3f> normals_;
    std::vector<Eigen::Vector2f> uvs_;
    std::vector<Eigen::Vector4f> colors_;
    std::vector<u32> slots_;
    std::function<f32(const Vec3 &, const Vec3 &)> occlusion_;
};

/// What shelters a front door: a slab awning, a kit canopy or porch (house_kit.py), or only its steps.
enum class Entrance : u8 { None, Awning, Canopy, Porch };

/// The colors and proportions a building draws with, picked per building from its kind's color schemes, which follow
/// the pastel towns of the Pokemon games: light warm walls, earthy roofs, one muted accent, off-white trim.
struct Style {
    Color wall;
    Color ground_wall;
    Color roof;
    Color accent;
    Color trim{0.94F, 0.92F, 0.87F};
    Color plinth{0.62F, 0.59F, 0.55F};
    Color glass{0.40F, 0.52F, 0.60F};
    Color deck{0.60F, 0.60F, 0.60F};
    Color door{0.50F, 0.36F, 0.26F};
    f64 floor_height{3.0};
    f64 plinth_height{0.45};
    /// Bays are about this wide; each holds one opening.
    f64 bay{3.0};
    f64 window_width{1.2};
    f64 window_height{1.4};
    f64 sill{0.9};
    f64 pitch{35.0 * pi / 180.0};
    bool shutters{};
    bool bands{};
    bool chimney{};
    Entrance entrance{Entrance::Awning};
    /// Whether windows carry flower boxes, and of which module.
    bool flower_boxes{};
    BuildingModule flowers{BuildingModule::FlowerBoxRed};
};

Color shade(const Color &color, f32 factor) { return (color * factor).cwiseMin(1.0F); }

/// A wall, roof and accent picked together, so a building's colors always agree.
struct Scheme {
    Color wall;
    Color roof;
    Color accent;
};

Style styleFor(const BuildingShape &shape, Rng &rng) {
    static const std::array<Scheme, 8> house_schemes{{
        {{0.97F, 0.91F, 0.78F}, {0.80F, 0.42F, 0.30F}, {0.48F, 0.62F, 0.46F}}, // cream, terracotta, sage
        {{0.97F, 0.95F, 0.90F}, {0.40F, 0.49F, 0.62F}, {0.36F, 0.48F, 0.64F}}, // white, slate blue, dusty blue
        {{0.98F, 0.85F, 0.70F}, {0.60F, 0.40F, 0.30F}, {0.36F, 0.60F, 0.58F}}, // peach, brown, teal
        {{0.86F, 0.92F, 0.80F}, {0.40F, 0.42F, 0.46F}, {0.74F, 0.44F, 0.32F}}, // sage, charcoal, rust
        {{0.84F, 0.90F, 0.95F}, {0.28F, 0.52F, 0.54F}, {0.86F, 0.68F, 0.34F}}, // blue grey, teal, mustard
        {{0.99F, 0.91F, 0.68F}, {0.72F, 0.36F, 0.28F}, {0.34F, 0.52F, 0.40F}}, // butter, red brown, forest
        {{0.97F, 0.85F, 0.81F}, {0.42F, 0.56F, 0.40F}, {0.84F, 0.84F, 0.78F}}, // rose, moss, cream
        {{0.95F, 0.89F, 0.80F}, {0.66F, 0.46F, 0.34F}, {0.66F, 0.38F, 0.34F}}, // stone, umber, brick
    }};
    static const std::array<Color, 5> apartment_walls{{{0.92F, 0.90F, 0.85F},
                                                       {0.90F, 0.84F, 0.76F},
                                                       {0.84F, 0.87F, 0.89F},
                                                       {0.92F, 0.84F, 0.79F},
                                                       {0.87F, 0.89F, 0.83F}}};
    static const std::array<Color, 4> civic_walls{
        {{0.95F, 0.86F, 0.66F}, {0.74F, 0.84F, 0.89F}, {0.93F, 0.77F, 0.69F}, {0.79F, 0.87F, 0.76F}}};
    static const std::array<Color, 2> shed_walls{{{0.74F, 0.67F, 0.58F}, {0.72F, 0.76F, 0.78F}}};

    Style style;
    const auto f = static_cast<f32>(rng.range(0.96, 1.02));
    const Scheme &scheme = rng.pick(house_schemes);
    style.accent = scheme.accent;
    style.roof = scheme.roof;
    switch (shape.kind) {
    case BuildingKind::House:
        style.wall = shade(scheme.wall, f);
        style.ground_wall = style.wall;
        style.floor_height = 2.9;
        style.bay = rng.range(2.6, 3.2);
        style.window_width = 1.1;
        style.window_height = 1.3;
        style.shutters = rng.chance(0.6);
        style.chimney = rng.chance(0.6);
        style.pitch = rng.range(30.0, 40.0) * pi / 180.0;
        break;
    case BuildingKind::Apartments:
        style.wall = shade(rng.pick(apartment_walls), f);
        style.ground_wall = Color(0.80F, 0.74F, 0.66F);
        style.floor_height = 2.9;
        style.plinth_height = 0.5;
        style.bay = rng.range(2.8, 3.3);
        style.window_width = 1.4;
        style.window_height = 1.5;
        style.sill = 0.85;
        style.bands = true;
        style.pitch = 28.0 * pi / 180.0;
        break;
    case BuildingKind::Civic:
        style.wall = shade(rng.pick(civic_walls), f);
        style.ground_wall = style.wall;
        style.floor_height = 3.6;
        style.plinth_height = 0.6;
        style.bay = 3.4;
        style.window_width = 1.8;
        style.window_height = 1.8;
        style.sill = 0.8;
        style.bands = true;
        break;
    case BuildingKind::Greenhouse:
        style.wall = Color(0.95F, 0.96F, 0.96F);
        style.ground_wall = style.wall;
        style.glass = Color(0.80F, 0.92F, 0.90F);
        style.floor_height = 3.0;
        style.plinth_height = 0.15;
        style.pitch = 25.0 * pi / 180.0;
        break;
    case BuildingKind::Shed:
        style.wall = shade(rng.pick(shed_walls), f);
        style.ground_wall = style.wall;
        style.roof = Color(0.55F, 0.58F, 0.62F);
        style.floor_height = 3.2;
        style.plinth_height = 0.2;
        style.bay = 4.0;
        style.window_width = 0.9;
        style.window_height = 0.6;
        style.sill = 1.8;
        style.pitch = 20.0 * pi / 180.0;
        break;
    }
    if (shape.kind == BuildingKind::House) {
        // A stream of its own, so the kit's choices leave the colors and the chimney each building had before them.
        Rng details(shape.seed ^ 0x6b6974ULL);
        const f64 entrance = details.next();
        style.entrance = entrance < 0.4 ? Entrance::Canopy : (entrance < 0.75 ? Entrance::Porch : Entrance::Awning);
        style.flower_boxes = details.chance(0.55);
        static const std::array<BuildingModule, 3> flowers{
            {BuildingModule::FlowerBoxRed, BuildingModule::FlowerBoxYellow, BuildingModule::FlowerBoxBlue}};
        style.flowers = details.pick(flowers);
    }
    return style;
}

enum class Opening : u8 { Window, Door, Shopfront, BalconyDoor };

/// Roofs overhang the walls by `eave_overhang` in slabs `roof_thickness` thick, and gutters of `gutter_radius` hang
/// under their eaves, centered `gutter_out` past them. Downpipes stand `pipe_out` off the wall, so house_kit.py's
/// downpipe head, `pipe_head_height` tall, reaches HEAD_REACH = eave_overhang + gutter_out - pipe_out out to the
/// gutter; its shoe is `pipe_shoe_height` tall.
constexpr f64 eave_overhang = 0.45;
constexpr f64 roof_thickness = 0.16;
constexpr f64 gutter_out = 0.05;
constexpr f64 gutter_radius = 0.065;
constexpr f64 pipe_out = 0.1;
constexpr f64 pipe_head_height = 0.36;
constexpr f64 pipe_shoe_height = 0.3;
/// Heights above the floor the entrances' kit modules and slabs reach (house_kit.py's porch and canopy).
constexpr f64 porch_height = 2.95;
constexpr f64 canopy_height = 3.25;
constexpr f64 awning_height = 2.5;
/// lot_kit.py's run sections are `lot_section` long, and its gate closes a gap `lot_gate_gap` wide between posts.
constexpr f64 lot_section = 2.0;
constexpr f64 lot_gate_gap = 1.12;

/// An opening in one floor of one wall: from `x0` to `x1` along the wall and `z0` to `z1` up.
struct Hole {
    f64 x0, x1, z0, z1;
    Opening kind;
};

/// The facade grammar of one building: a wall splits into floors, a floor into bays, a bay into its opening and the
/// wall around it (Mueller et al., "Procedural Modeling of Buildings", SIGGRAPH 2006, without its occlusion queries).
class Grammar {
public:
    Grammar(const BuildingShape &shape, MeshBuilder &mesh)
        : shape_(shape), mesh_(mesh), rng_(shape.seed), style_(styleFor(shape, rng_)), ring_(shape.ring) {}

    void grow() {
        // The lot follows the walls and entrance the building grew: its path leads from the door's steps.
        growBuilding();
        dressLot();
    }

private:
    void growBuilding() {
        const Rect rect = boundingRect(ring_);
        const f64 area = signedArea(ring_);
        RoofKind roof = shape_.roof;
        front_ = shape_.front;
        const bool pitched = roof != RoofKind::Flat;
        std::vector<Rect> wings;
        if (pitched && area >= pitched_rectangularity * 4.0 * rect.half_long * rect.half_short) {
            snapToRect(rect);
        } else if (pitched && shape_.kind != BuildingKind::Greenhouse) {
            if (Option<WingSplit> split = splitIntoWings(ring_, rect); split.has_value() && split->wings.size() > 1) {
                ring_ = std::move(split->ring);
                wings = std::move(split->wings);
            } else {
                roof = RoofKind::Flat;
            }
        } else if (pitched) {
            roof = RoofKind::Flat;
        }
        floor_ = shape_.ground_max + style_.plinth_height;
        top_ = floor_ + (static_cast<f64>(shape_.levels) * style_.floor_height);
        wings_ = wings;
        if (roof != RoofKind::Flat && shape_.kind != BuildingKind::Greenhouse) {
            // A door under an eave keeps what shelters it below the gutter; one in a gable end has the wall above.
            bool under_eave = true;
            if (wings.empty() && roof == RoofKind::Gabled && front_) {
                const Vec2 d = ring_[(*front_ + 1) % ring_.size()] - ring_[*front_];
                under_eave = std::abs(d.normalized().dot(rect.axis)) > 0.7;
            }
            if (under_eave) {
                entrance_ceiling_ =
                    top_ - (eave_overhang * std::tan(style_.pitch)) - roof_thickness - (2.0 * gutter_radius);
            }
        }
        occlude(roof != RoofKind::Flat || !wings.empty());
        if (shape_.kind == BuildingKind::Greenhouse) {
            // The plinth reaches below the lowest ground under the footprint, so a building on a slope never floats.
            mesh_.prism(offsetRing(ring_, 0.06), shape_.ground_min - 0.8, floor_, style_.plinth, true, false);
            greenhouse(rect, roof);
            return;
        }
        // Rounding follows the roofs' choice of rectangles, which want the sharp footprint, and precedes everything
        // drawn around the walls, which then follows the rounded corners.
        roundCorners();
        mesh_.prism(offsetRing(ring_, 0.06), shape_.ground_min - 0.8, floor_, style_.plinth, true, false, false,
                    building_stone_slot);
        for (usize edge = 0; edge < ring_.size(); ++edge) {
            facade(edge);
        }
        if (style_.bands) {
            for (u32 level = 1; level < shape_.levels; ++level) {
                band(floor_ + (level * style_.floor_height) - 0.06, 0.18, 0.07, style_.trim);
            }
        }
        if (!wings.empty()) {
            const auto main = std::max_element(wings.begin(), wings.end(), [](const Rect &a, const Rect &b) {
                return a.half_long * a.half_short < b.half_long * b.half_short;
            });
            for (usize wing = 0; wing < wings.size(); ++wing) {
                hipped(wings[wing], wings.begin() + static_cast<std::ptrdiff_t>(wing) == main, wing);
            }
            return;
        }
        switch (roof) {
        case RoofKind::Gabled:
            gabled(rect);
            break;
        case RoofKind::Hipped:
            hipped(rect);
            break;
        default:
            flat(rect);
            break;
        }
    }

    /// Soft shading baked into the vertex colors: walls darken toward the ground they stand in and, under eaves,
    /// toward the roof's shadow; roofs darken toward their eaves. Lit from one sun, flat colored boxes otherwise read
    /// as cut paper.
    void occlude(bool eaves) {
        const f64 ground = shape_.ground_max;
        const f64 floor = floor_;
        const f64 top = top_;
        const auto smooth = [](f64 e0, f64 e1, f64 x) {
            const f64 t = std::clamp((x - e0) / (e1 - e0), 0.0, 1.0);
            return t * t * (3.0 - (2.0 * t));
        };
        mesh_.setOcclusion([=](const Vec3 &p, const Vec3 &n) {
            f64 light = 1.0;
            if (std::abs(n.z()) < 0.7) {
                light = 0.76 + (0.24 * smooth(ground - 0.2, floor + 1.2, p.z()));
                if (eaves) {
                    light *= 1.0 - (0.16 * smooth(top - 1.4, top, p.z()));
                }
            } else if (n.z() > 0.3 && eaves && p.z() > top - 1.0) {
                light = 0.84 + (0.16 * smooth(top - 0.3, top + 2.0, p.z()));
            }
            return static_cast<f32>(light);
        });
    }

    /// Rounds the footprint's convex corners to arcs of `corner_radius` in `corner_segments` strips, so a corner
    /// turns from one wall's shading to the next's rather than breaking hard. `arc_` marks the strips among the
    /// ring's edges and the front follows its edge to its new index.
    void roundCorners() {
        constexpr f64 corner_radius = 0.3;
        constexpr u32 corner_segments = 3;
        const usize n = ring_.size();
        std::vector<Vec2> points;
        std::vector<Vec2> normals;
        std::vector<bool> arc;
        Option<u32> front;
        for (usize i = 0; i < n; ++i) {
            const Vec2 &p = ring_[i];
            const Vec2 in = p - ring_[(i + n - 1) % n];
            const Vec2 out = ring_[(i + 1) % n] - p;
            const f64 turn = std::atan2(cross(in, out), in.dot(out));
            const f64 cut = corner_radius * std::tan(0.5 * turn);
            const bool round = turn > 0.3 && turn < 2.0 && in.norm() > 3.0 * cut && out.norm() > 3.0 * cut;
            if (round) {
                const Vec2 d0 = in.normalized();
                const Vec2 n0 = outward(d0);
                const Vec2 center = p - (d0 * cut) - (n0 * corner_radius);
                for (u32 k = 0; k <= corner_segments; ++k) {
                    const f64 a = turn * k / corner_segments;
                    const Vec2 normal(n0.x() * std::cos(a) - n0.y() * std::sin(a),
                                      n0.x() * std::sin(a) + n0.y() * std::cos(a));
                    points.push_back(center + (normal * corner_radius));
                    normals.push_back(normal);
                    arc.push_back(k < corner_segments);
                }
            } else {
                points.push_back(p);
                normals.push_back(outward(out));
                arc.push_back(false);
            }
            if (front_ && *front_ == i) {
                front = static_cast<u32>(points.size() - 1);
            }
        }
        ring_ = std::move(points);
        corner_normals_ = std::move(normals);
        arc_ = std::move(arc);
        front_ = front;
    }

    /// A pitched roof covers the bounding rectangle, so the walls follow it too; the front moves to the rectangle's
    /// side facing the way the old front did.
    void snapToRect(const Rect &rect) {
        Vec2 facing = Vec2::Zero();
        if (front_) {
            facing = outward(ring_[(*front_ + 1) % ring_.size()] - ring_[*front_]);
        }
        ring_ = rect.corners();
        if (front_) {
            u32 best = 0;
            for (u32 i = 0; i < 4; ++i) {
                if (outward(ring_[(i + 1) % 4] - ring_[i]).dot(facing) >
                    outward(ring_[(best + 1) % 4] - ring_[best]).dot(facing)) {
                    best = i;
                }
            }
            front_ = best;
        }
    }

    /// A band of `height` from `z`, standing `depth` proud of the walls all around.
    void band(f64 z, f64 height, f64 depth, const Color &color) {
        const std::vector<Vec2> out = offsetRing(ring_, depth);
        mesh_.prism(out, z, z + height, color, false, false);
        for (usize i = 0; i < ring_.size(); ++i) {
            const usize j = (i + 1) % ring_.size();
            mesh_.quad(MeshBuilder::at(ring_[i], z + height), MeshBuilder::at(ring_[j], z + height),
                       MeshBuilder::at(out[j], z + height), MeshBuilder::at(out[i], z + height), Vec3::UnitZ(), color);
            mesh_.quad(MeshBuilder::at(ring_[i], z), MeshBuilder::at(ring_[j], z), MeshBuilder::at(out[j], z),
                       MeshBuilder::at(out[i], z), -Vec3::UnitZ(), color);
        }
    }

    bool isFront(usize edge) const { return front_ && *front_ == edge; }

    /// The longest edges other than the front carry balconies.
    bool hasBalconies(usize edge, f64 length) const {
        return shape_.kind == BuildingKind::Apartments && !isFront(edge) && length >= 8.0;
    }

    void facade(usize edge) {
        const Vec2 &p0 = ring_[edge];
        const Vec2 &p1 = ring_[(edge + 1) % ring_.size()];
        const f64 length = (p1 - p0).norm();
        if (length < epsilon) {
            return;
        }
        if (edge < arc_.size() && arc_[edge]) {
            const Vec2 &n0 = corner_normals_[edge];
            const Vec2 &n1 = corner_normals_[(edge + 1) % ring_.size()];
            for (u32 level = 0; level < shape_.levels; ++level) {
                const f64 z0 = floor_ + (level * style_.floor_height);
                mesh_.strip(p0, p1, n0, n1, z0, z0 + style_.floor_height,
                            level == 0 ? style_.ground_wall : style_.wall);
            }
            return;
        }
        const Vec2 t = (p1 - p0) / length;
        const Vec2 n = outward(p1 - p0);
        const auto bays = static_cast<u32>(length >= 1.8 ? std::max(1.0, std::floor(length / style_.bay)) : 0.0);
        const f64 bay = bays > 0 ? length / bays : length;
        const bool balconies = hasBalconies(edge, length);
        for (u32 level = 0; level < shape_.levels; ++level) {
            const f64 z0 = floor_ + (level * style_.floor_height);
            const f64 z1 = z0 + style_.floor_height;
            std::vector<Hole> holes;
            for (u32 b = 0; b < bays; ++b) {
                const f64 mid = (b + 0.5) * bay;
                Opening kind = Opening::Window;
                f64 width = style_.window_width;
                f64 bottom = z0 + style_.sill;
                f64 head = bottom + style_.window_height;
                const bool door_bay = b == bays / 2 || (length > 30.0 && (b == bays / 4 || b == (3 * bays) / 4));
                if (level == 0 && isFront(edge) && door_bay) {
                    kind = Opening::Door;
                    width = shape_.kind == BuildingKind::Civic ? 2.2 : 1.2;
                    bottom = z0;
                    head = z0 + 2.2;
                } else if (level == 0 && shape_.kind == BuildingKind::Civic) {
                    kind = Opening::Shopfront;
                    bottom = z0 + 0.5;
                    head = z0 + 2.7;
                } else if (balconies && level > 0 && b % 2 == 0) {
                    kind = Opening::BalconyDoor;
                    width = 1.0;
                    bottom = z0;
                    head = z0 + 2.2;
                }
                width = std::min(width, bay - 0.6);
                head = std::min(head, z1 - 0.3);
                if (width < 0.5 || head - bottom < 0.4) {
                    continue;
                }
                holes.push_back({mid - (0.5 * width), mid + (0.5 * width), bottom, head, kind});
                if (kind == Opening::Door && !door_) {
                    door_ = Door{p0, t, n, length, mid};
                }
            }
            const Color &wall = level == 0 ? style_.ground_wall : style_.wall;
            wallAround(p0, t, n, length, z0, z1, holes, wall);
            for (const Hole &hole : holes) {
                opening(p0, t, n, hole, z0, bay, length);
            }
        }
    }

    /// The wall of one floor, a grid cut at every opening's sides, without the cells the openings take.
    void wallAround(const Vec2 &p0, const Vec2 &t, const Vec2 &n, f64 length, f64 z0, f64 z1,
                    const std::vector<Hole> &holes, const Color &color) {
        std::vector<f64> xs{0.0, length};
        std::vector<f64> zs{z0, z1};
        // Extra rows where occlude() bends, so its shading curves rather than ramping across a whole floor.
        for (const f64 z : {floor_ + 1.2, top_ - 1.0}) {
            if (z > z0 + epsilon && z < z1 - epsilon) {
                zs.push_back(z);
            }
        }
        for (const Hole &hole : holes) {
            xs.insert(xs.end(), {hole.x0, hole.x1});
            zs.insert(zs.end(), {hole.z0, hole.z1});
        }
        const auto unique = [](std::vector<f64> &values) {
            std::sort(values.begin(), values.end());
            values.erase(std::unique(values.begin(), values.end(), [](f64 a, f64 b) { return b - a < epsilon; }),
                         values.end());
        };
        unique(xs);
        unique(zs);
        const Vec3 facing(n.x(), n.y(), 0.0);
        const auto point = [&](f64 x, f64 z) { return MeshBuilder::at(p0 + (t * x), z); };
        for (usize i = 0; i + 1 < xs.size(); ++i) {
            for (usize j = 0; j + 1 < zs.size(); ++j) {
                const f64 xm = 0.5 * (xs[i] + xs[i + 1]);
                const f64 zm = 0.5 * (zs[j] + zs[j + 1]);
                const bool cut = std::any_of(holes.begin(), holes.end(), [&](const Hole &h) {
                    return xm > h.x0 && xm < h.x1 && zm > h.z0 && zm < h.z1;
                });
                if (!cut) {
                    mesh_.quad(point(xs[i], zs[j]), point(xs[i + 1], zs[j]), point(xs[i + 1], zs[j + 1]),
                               point(xs[i], zs[j + 1]), facing, color, building_plaster_slot);
                }
            }
        }
    }

    /// An opening's recess: its four reveals and what fills it at the back, and its sill, shutters, flower box, steps,
    /// entrance or balcony, on a wall `length` long.
    void opening(const Vec2 &p0, const Vec2 &t, const Vec2 &n, const Hole &hole, f64 floor, f64 bay, f64 length) {
        const bool door = hole.kind == Opening::Door;
        const f64 depth = door ? 0.2 : 0.14;
        const Vec3 facing(n.x(), n.y(), 0.0);
        const auto point = [&](f64 x, f64 z, f64 out) { return MeshBuilder::at(p0 + (t * x) + (n * out), z); };
        const Vec3 along(t.x(), t.y(), 0.0);
        mesh_.quad(point(hole.x0, hole.z0, 0.0), point(hole.x0, hole.z0, -depth), point(hole.x0, hole.z1, -depth),
                   point(hole.x0, hole.z1, 0.0), along, style_.trim);
        mesh_.quad(point(hole.x1, hole.z0, 0.0), point(hole.x1, hole.z0, -depth), point(hole.x1, hole.z1, -depth),
                   point(hole.x1, hole.z1, 0.0), -along, style_.trim);
        mesh_.quad(point(hole.x0, hole.z1, 0.0), point(hole.x1, hole.z1, 0.0), point(hole.x1, hole.z1, -depth),
                   point(hole.x0, hole.z1, -depth), -Vec3::UnitZ(), style_.trim);
        mesh_.quad(point(hole.x0, hole.z0, 0.0), point(hole.x1, hole.z0, 0.0), point(hole.x1, hole.z0, -depth),
                   point(hole.x0, hole.z0, -depth), Vec3::UnitZ(), style_.trim);
        const bool glazed = !door;
        const f64 mid = 0.5 * (hole.x0 + hole.x1);
        if (glazed) {
            // The pane's uv is its room's front wall, the bay wide and the floor high, shifted by twice the room's
            // variant (render/shader/window.py), which hashes from where the window is.
            const Vec2 at = p0 + (t * mid);
            const auto variant = static_cast<f64>(
                mix64(shape_.seed ^ (static_cast<u64>(std::llround(at.x() * 10.0)) * 0x9e3779b97f4a7c15ULL) ^
                      (static_cast<u64>(std::llround(at.y() * 10.0)) * 0xc2b2ae3d27d4eb4fULL) ^
                      static_cast<u64>(std::llround(floor * 10.0))) %
                64U);
            const f64 left = mid - (0.5 * bay);
            const auto cell = [&](f64 x, f64 z) {
                return Vec2(((x - left) / bay) + (2.0 * variant), (z - floor) / style_.floor_height);
            };
            mesh_.pane({point(hole.x0, hole.z0, -depth), point(hole.x1, hole.z0, -depth),
                        point(hole.x1, hole.z1, -depth), point(hole.x0, hole.z1, -depth)},
                       {cell(hole.x0, hole.z0), cell(hole.x1, hole.z0), cell(hole.x1, hole.z1), cell(hole.x0, hole.z1)},
                       facing, Color(1.0F, 1.0F, 1.0F));
        } else {
            mesh_.quad(point(hole.x0, hole.z0, -depth), point(hole.x1, hole.z0, -depth),
                       point(hole.x1, hole.z1, -depth), point(hole.x0, hole.z1, -depth), facing, style_.door,
                       building_wood_slot);
        }
        const f64 width = hole.x1 - hole.x0;
        const auto bar = [&](f64 x, f64 half_along, f64 z0, f64 z1) {
            mesh_.box(p0 + (t * x) - (n * (depth - 0.025)), t, half_along, 0.025, z0, z1, style_.trim);
        };
        if (glazed) {
            // Mullions: a transom across the upper third and a post down the middle of a wide opening.
            const f64 transom = hole.z0 + (0.66 * (hole.z1 - hole.z0));
            bar(mid, 0.5 * width, transom - 0.03, transom + 0.03);
            if (width >= 1.0) {
                bar(mid, 0.03, hole.z0, hole.z1);
            }
        }
        // Boxes on the wall stand from `sunk` inside it, so their backs hide in the wall rather than lie on it.
        const auto proud = [&](f64 x, f64 half_along, f64 reach, f64 z0, f64 z1, const Color &color,
                               u32 slot = building_matte_slot) {
            mesh_.box(p0 + (t * x) + (n * (0.5 * (reach - sunk))), t, half_along, 0.5 * (reach + sunk), z0, z1, color,
                      slot);
        };
        if (hole.kind == Opening::Window) {
            // The sill module is 1 m wide, stretched to stand 0.1 m past the reveals.
            place(BuildingModule::Sill, point(mid, hole.z0 - 0.07, 0.0), n, Vec3(width + 0.2, 1.0, 1.0));
            if (style_.shutters && width + 1.0 < bay) {
                for (const f64 side : {hole.x0 - 0.24, hole.x1 + 0.24}) {
                    place(BuildingModule::Shutter, point(side, hole.z0, 0.0), n, Vec3(1.0, hole.z1 - hole.z0, 1.0),
                          style_.accent);
                }
            }
            const Vec2 at = p0 + (t * mid);
            const u64 hash = mix64(shape_.seed ^ 0x666c6f776572ULL ^
                                   (static_cast<u64>(std::llround(at.x() * 10.0)) * 0x9e3779b97f4a7c15ULL) ^
                                   (static_cast<u64>(std::llround(at.y() * 10.0)) * 0xc2b2ae3d27d4eb4fULL) ^
                                   static_cast<u64>(std::llround(floor * 10.0)));
            if (style_.flower_boxes && width >= 0.95 && hash % 100U < 60U) {
                place(style_.flowers, point(mid, hole.z0, 0.0), n, Vec3::Ones());
            }
        }
        if (door) {
            entrance(p0, t, n, hole, floor, length, proud);
        }
        if (hole.kind == Opening::BalconyDoor) {
            const f64 half = std::min(0.42 * bay, (0.5 * width) + 0.9);
            const f64 reach = 1.2;
            proud(mid, half, reach, floor - 0.16, floor, style_.trim);
            mesh_.box(p0 + (t * mid) + (n * (reach - 0.03)), t, half, 0.03, floor, floor + 1.0, style_.wall,
                      building_plaster_slot);
            for (const f64 side : {-1.0, 1.0}) {
                proud(mid + (side * (half - 0.03)), 0.03, reach, floor, floor + 1.0, style_.wall,
                      building_plaster_slot);
            }
            mesh_.box(p0 + (t * mid) + (n * (reach - 0.03)), t, half + 0.02, 0.05, floor + 1.0, floor + 1.06,
                      style_.trim);
        }
    }

    /// Places `module` with its pivot at grammar point `at` and its front facing horizontal unit `out`, scaled by
    /// `scale` along its own axes.
    /// `ground_reach` stands the module on the lot's ground (BuildingPart::ground_reach), `at` then above it.
    void place(BuildingModule module, const Vec3 &at, const Vec2 &out, const Vec3 &scale, Option<Color> tint = none,
               Option<f64> ground_reach = none) {
        const Vec3 front(out.x(), out.y(), 0.0);
        BuildingPart part;
        part.module = module;
        part.axes.col(0) = toSite(Vec3::UnitZ().cross(front));
        part.axes.col(1) = toSite(Vec3::UnitZ());
        part.axes.col(2) = toSite(front);
        part.scale = scale;
        part.position = toSite(at);
        part.tint = tint;
        part.ground_reach = ground_reach;
        parts_.push_back(std::move(part));
    }

    /// Steps from the ground up to the floor of a door at `mid`, `half` wide each way: the top one is a landing
    /// reaching `landing` from the wall, each lower one 0.3 m farther. `first` skips the top ones a porch's deck takes.
    template <typename Proud> void stairs(Proud &proud, f64 mid, f64 floor, f64 half, f64 landing, u32 first) {
        const f64 rise = floor - shape_.ground_min;
        const auto steps = static_cast<u32>(std::clamp(std::round(rise / 0.18), 1.0, 6.0));
        for (u32 i = first; i < steps; ++i) {
            proud(mid, half, landing + (0.3 * i), shape_.ground_min - 0.3, floor - (rise * i / steps), style_.plinth,
                  building_stone_slot);
        }
        door_reach_ = std::max(door_reach_, landing + (0.3 * (steps - 1)));
    }

    /// What shelters a door: its style's entrance, unless that would rise into the gutter above, then a lower one. A
    /// wall takes one porch, which needs room beside the door for its roof.
    template <typename Proud>
    void entrance(const Vec2 &p0, const Vec2 &t, const Vec2 &n, const Hole &hole, f64 floor, f64 length, Proud &proud) {
        const f64 mid = 0.5 * (hole.x0 + hole.x1);
        const f64 width = hole.x1 - hole.x0;
        Entrance kind = style_.entrance;
        if (kind == Entrance::Porch && (porched_ || mid < 1.7 || length - mid < 1.7)) {
            kind = Entrance::Canopy;
        }
        const auto reach = [](Entrance e) {
            return e == Entrance::Porch ? porch_height : (e == Entrance::Canopy ? canopy_height : awning_height);
        };
        if (kind != Entrance::None && floor + reach(kind) > entrance_ceiling_) {
            kind = floor + awning_height <= entrance_ceiling_ ? Entrance::Awning : Entrance::None;
        }
        const Vec3 base = MeshBuilder::at(p0 + (t * mid), floor);
        door_clear_ = kind == Entrance::Porch ? 1.6 : (0.5 * width) + 0.45;
        switch (kind) {
        case Entrance::Porch: {
            porched_ = true;
            const Color deck(0.72F, 0.55F, 0.38F);
            proud(mid, 1.45, 1.75, floor - 0.1, floor, deck, building_wood_slot);
            proud(mid, 1.4, 1.7, shape_.ground_min - 0.3, floor - 0.1, style_.plinth, building_stone_slot);
            stairs(proud, mid, floor, 0.65, 1.75, 1);
            place(BuildingModule::Porch, base, n, Vec3::Ones(), style_.roof);
            break;
        }
        case Entrance::Canopy:
            stairs(proud, mid, floor, (0.5 * width) + 0.35, 0.9, 0);
            place(BuildingModule::Canopy, MeshBuilder::at(p0 + (t * mid), hole.z1 + 0.05), n, Vec3::Ones(),
                  style_.roof);
            break;
        case Entrance::Awning:
            stairs(proud, mid, floor, (0.5 * width) + 0.35, 0.9, 0);
            proud(mid, (0.5 * width) + 0.4, 1.0, hole.z1 + 0.15, hole.z1 + 0.3, style_.accent);
            break;
        case Entrance::None:
            stairs(proud, mid, floor, (0.5 * width) + 0.35, 0.9, 0);
            break;
        }
    }

    /// The parts of [t0, t1] of the line from `a` to `b` outside every wing but `self`, each grown by `margin`: where
    /// wings meet, an eave of one runs under the other's roof.
    std::vector<std::pair<f64, f64>> outsideWings(const Vec2 &a, const Vec2 &b, Option<usize> self, f64 margin) const {
        std::vector<std::pair<f64, f64>> spans{{0.0, 1.0}};
        for (usize w = 0; w < wings_.size(); ++w) {
            if (self && *self == w) {
                continue;
            }
            const Rect &r = wings_[w];
            // Slabs: the line's coordinates along and across the wing are linear in t.
            f64 t0 = 0.0;
            f64 t1 = 1.0;
            const Vec2 d = b - a;
            for (const auto &[axis, half] : {std::pair{r.axis, r.half_long}, std::pair{r.across(), r.half_short}}) {
                const f64 start = (a - r.center).dot(axis);
                const f64 rate = d.dot(axis);
                const f64 limit = half + margin;
                if (std::abs(rate) < epsilon) {
                    if (std::abs(start) >= limit) {
                        t1 = -1.0;
                    }
                    continue;
                }
                f64 enter = (-limit - start) / rate;
                f64 leave = (limit - start) / rate;
                if (enter > leave) {
                    std::swap(enter, leave);
                }
                t0 = std::max(t0, enter);
                t1 = std::min(t1, leave);
            }
            if (t1 <= t0) {
                continue;
            }
            std::vector<std::pair<f64, f64>> kept;
            for (const auto &[s0, s1] : spans) {
                if (s0 < t0) {
                    kept.emplace_back(s0, std::min(s1, t0));
                }
                if (s1 > t1) {
                    kept.emplace_back(std::max(s0, t1), s1);
                }
            }
            spans = std::move(kept);
        }
        return spans;
    }

    /// Whether `p` lies on the outside of a wall: within a few centimeters of the footprint's outline.
    bool onWall(const Vec2 &p) const {
        for (usize i = 0; i < ring_.size(); ++i) {
            const Vec2 &a = ring_[i];
            const Vec2 d = ring_[(i + 1) % ring_.size()] - a;
            const f64 s = std::clamp((p - a).dot(d) / std::max(d.squaredNorm(), epsilon), 0.0, 1.0);
            if ((a + (d * s) - p).norm() < 0.08) {
                return true;
            }
        }
        return false;
    }

    /// A half-round gutter along an eave from `a` to `b` at height `z`, the eave's edge, hanging just below it.
    void gutter(const Vec2 &a, const Vec2 &b, f64 z) {
        std::vector<Vec2> profile;
        constexpr u32 segments = 5;
        for (u32 k = 0; k <= segments; ++k) {
            const f64 angle = -pi * k / segments;
            profile.emplace_back(gutter_radius * std::cos(angle), gutter_radius * std::sin(angle));
        }
        // The last edge, from one rim to the other, is the open top, shaded as the channel inside.
        std::vector<Color> colors(profile.size(), style_.trim);
        colors.back() = shade(style_.trim, 0.55F);
        mesh_.sweep(MeshBuilder::at(a, z - 0.03), MeshBuilder::at(b, z - 0.03), Vec3::UnitZ(), profile, colors);
    }

    /// A downpipe from the gutter along an eave whose edge is at height `eave_z` down the wall at `wall`, facing
    /// `out`: the kit's head, a pipe stretched to fit and its shoe on the lowest ground under the footprint.
    void downpipe(const Vec2 &wall, const Vec2 &out, f64 eave_z) {
        if (!onWall(wall)) {
            return;
        }
        const Vec2 axis = wall + (out * pipe_out);
        // The head's mouth reaches 3 cm into the gutter's bottom.
        const f64 head = eave_z - 0.03 - gutter_radius + 0.03 - pipe_head_height;
        const f64 foot = shape_.ground_min;
        const f64 shoe_top = foot + pipe_shoe_height;
        if (head - shoe_top < 0.3) {
            return;
        }
        place(BuildingModule::DownpipeShoe, MeshBuilder::at(axis, foot), out, Vec3::Ones());
        place(BuildingModule::Downpipe, MeshBuilder::at(axis, shoe_top - 0.02), out,
              Vec3(1.0, head - shoe_top + 0.04, 1.0));
        place(BuildingModule::DownpipeHead, MeshBuilder::at(axis, head), out, Vec3::Ones());
    }

    /// The gutters along the eaves of `rect`'s roof, its long sides' (and with `ends`, its ends') edges at height
    /// `eave_z`, clipped where they run under another wing's roof, and a downpipe at one end of each long side's run,
    /// on opposite ends of the two, which the seed picks.
    void gutters(const Rect &rect, f64 eave_z, bool ends, Option<usize> wing) {
        const f64 b = rect.half_short + eave_overhang + gutter_out;
        const f64 a = rect.half_long + (ends ? eave_overhang + gutter_out : 0.3);
        const f64 pipe_end = (mix64(shape_.seed ^ 0x70697065ULL) & 1U) != 0U ? 1.0 : -1.0;
        const f64 margin = eave_overhang + gutter_out + 0.05;
        for (const f64 side : {-1.0, 1.0}) {
            const Vec2 p0 = rect.at(-a, side * b);
            const Vec2 p1 = rect.at(a, side * b);
            const Vec2 out = rect.across() * side;
            const auto spans = outsideWings(p0, p1, wing, margin);
            for (const auto &[t0, t1] : spans) {
                gutter(p0 + ((p1 - p0) * t0), p0 + ((p1 - p0) * t1), eave_z);
            }
            // The pipe takes the run's end toward `pipe_end * side`, 0.15 m in from a corner of the walls, or 0.3 m
            // back from where a run stops under another wing.
            const f64 toward = pipe_end * side;
            for (const auto &[t0, t1] : spans) {
                if ((t1 - t0) * 2.0 * a < 1.5) {
                    continue;
                }
                const f64 end = toward > 0.0 ? t1 : t0;
                const bool corner = toward > 0.0 ? end > 1.0 - epsilon : end < epsilon;
                const f64 along = corner ? toward * (rect.half_long - 0.15) : (-a + (2.0 * a * end)) - (toward * 0.3);
                downpipe(rect.at(along, side * rect.half_short), out, eave_z);
                break;
            }
            if (!ends) {
                continue;
            }
            const Vec2 q0 = rect.at(side * a, -b);
            const Vec2 q1 = rect.at(side * a, b);
            for (const auto &[t0, t1] : outsideWings(q0, q1, wing, margin)) {
                gutter(q0 + ((q1 - q0) * t0), q0 + ((q1 - q0) * t1), eave_z);
            }
        }
    }

    /// A rounded cap of tiles half `width` across over a roof edge from `a` to `b`, whose faces meet below it
    /// around `up`.
    void ridgeCap(const Vec3 &a, const Vec3 &b, const Vec3 &up, f64 width) {
        const f64 w = width;
        const std::vector<Vec2> profile{
            {-w, -w},       {w, -w}, {0.9 * w, 0.0}, {0.6 * w, 0.47 * w}, {0.0, 0.62 * w}, {-0.6 * w, 0.47 * w},
            {-0.9 * w, 0.0}};
        mesh_.sweep(a, b, up, profile, {shade(style_.roof, 0.82F)}, building_roof_slot);
    }

    /// A flat roof behind a parapet capped in trim, with a stair house and a water tank on apartments.
    void flat(const Rect &rect) {
        const f64 parapet = shape_.kind == BuildingKind::Shed ? 0.25 : 0.7;
        const std::vector<Vec2> inner = offsetRing(ring_, -0.25);
        const bool walled = keepsShape(ring_, inner);
        for (usize i = 0; i < ring_.size(); ++i) {
            const usize j = (i + 1) % ring_.size();
            if (i < arc_.size() && arc_[i]) {
                mesh_.strip(ring_[i], ring_[j], corner_normals_[i], corner_normals_[j], top_, top_ + parapet,
                            style_.wall);
            } else {
                const Vec2 out = outward(ring_[j] - ring_[i]);
                mesh_.quad(MeshBuilder::at(ring_[i], top_), MeshBuilder::at(ring_[j], top_),
                           MeshBuilder::at(ring_[j], top_ + parapet), MeshBuilder::at(ring_[i], top_ + parapet),
                           Vec3(out.x(), out.y(), 0.0), style_.wall, building_plaster_slot);
            }
        }
        const f64 cap = top_ + parapet;
        if (walled) {
            mesh_.prism(inner, top_, cap, style_.wall, false, false, true, building_plaster_slot);
            for (usize i = 0; i < ring_.size(); ++i) {
                const usize j = (i + 1) % ring_.size();
                mesh_.quad(MeshBuilder::at(ring_[i], cap), MeshBuilder::at(ring_[j], cap),
                           MeshBuilder::at(inner[j], cap), MeshBuilder::at(inner[i], cap), Vec3::UnitZ(), style_.trim);
            }
            mesh_.prism(inner, top_ - 0.1, top_, style_.deck, true, false, false, building_stone_slot);
        } else {
            mesh_.prism(ring_, cap - 0.1, cap, style_.deck, true, false, false, building_stone_slot);
        }
        band(cap - 0.12, 0.12, 0.05, style_.trim);
        if (shape_.kind != BuildingKind::Apartments || !contains(ring_, rect.center)) {
            return;
        }
        const f64 hut = std::min(1.6, 0.4 * rect.half_long);
        if (hut > 0.6 && rect.half_short > 2.0) {
            mesh_.box(rect.center, rect.axis, hut, 1.3, top_, top_ + 2.6, style_.wall, building_plaster_slot);
            mesh_.box(rect.center, rect.axis, hut + 0.15, 1.45, top_ + 2.6, top_ + 2.8, style_.trim);
            const Vec2 tank = rect.at(std::min(rect.half_long - 2.0, hut + 2.2), 0.0);
            if (contains(ring_, tank) && rect.half_long > hut + 3.5) {
                mesh_.box(tank, rect.axis, 0.9, 0.9, top_, top_ + 0.5, style_.deck, building_stone_slot);
                mesh_.box(tank, rect.axis, 0.8, 0.8, top_ + 0.5, top_ + 2.0, style_.accent);
            }
        }
    }

    /// A roof slab of thickness `thick` under `top`, a face of the roof, with its underside in trim.
    void slab(const std::vector<Vec3> &top, const Vec3 &facing, f64 thick) {
        mesh_.face(top, facing, style_.roof, building_roof_slot);
        std::vector<Vec3> under = top;
        for (Vec3 &p : under) {
            p.z() -= thick;
        }
        mesh_.face(under, -facing, style_.trim);
    }

    /// The edges of the slab between eave corners `a` and `b`, facing `facing`.
    void fascia(const Vec3 &a, const Vec3 &b, const Vec3 &facing, f64 thick) {
        mesh_.quad(a, b, b - (Vec3::UnitZ() * thick), a - (Vec3::UnitZ() * thick), facing, style_.trim);
    }

    /// The ridge along the long axis over the walls' top, gable triangles closing the short ends.
    void gabled(const Rect &rect) {
        const f64 slope = std::tan(style_.pitch);
        const f64 eave = eave_overhang;
        const f64 verge = 0.3;
        const f64 thick = roof_thickness;
        const f64 a = rect.half_long + verge;
        const f64 b = rect.half_short + eave;
        const f64 ridge = top_ + (rect.half_short * slope);
        const f64 low = top_ - (eave * slope);
        const auto at = [&](f64 along, f64 side, f64 z) { return MeshBuilder::at(rect.at(along, side), z); };
        const Vec3 u(rect.axis.x(), rect.axis.y(), 0.0);
        const Vec2 v2 = rect.across();
        const Vec3 v(v2.x(), v2.y(), 0.0);
        for (const f64 side : {-1.0, 1.0}) {
            const Vec3 up = ((v * side * slope) + Vec3::UnitZ()).normalized();
            slab({at(-a, side * b, low), at(a, side * b, low), at(a, 0.0, ridge), at(-a, 0.0, ridge)}, up, thick);
            fascia(at(-a, side * b, low), at(a, side * b, low), v * side, thick);
            for (const f64 end : {-1.0, 1.0}) {
                mesh_.quad(at(end * a, side * b, low), at(end * a, 0.0, ridge), at(end * a, 0.0, ridge - thick),
                           at(end * a, side * b, low - thick), u * end, style_.trim);
            }
        }
        for (const f64 end : {-1.0, 1.0}) {
            const f64 wall = end * rect.half_long;
            // The gable starts where the rounded corners do, cut square there, so it does not fin out past them.
            const f64 cut = arc_.empty() ? 0.0 : std::min(0.3, 0.5 * rect.half_short);
            const f64 hs = rect.half_short - cut;
            mesh_.face({at(wall, -hs, top_), at(wall, hs, top_), at(wall, hs, top_ + (cut * slope)),
                        at(wall, 0.0, ridge), at(wall, -hs, top_ + (cut * slope))},
                       u * end, style_.wall, building_plaster_slot);
            if (shape_.kind == BuildingKind::House) {
                const f64 z = top_ + (0.35 * (ridge - top_));
                const Vec2 c = rect.at(wall + (end * (0.03 - (0.5 * sunk))), 0.0);
                mesh_.box(c, rect.axis, 0.03 + (0.5 * sunk), 0.42, z - 0.42, z + 0.42, style_.trim);
                mesh_.quad(MeshBuilder::at(rect.at(wall + (end * 0.065), -0.32), z - 0.32),
                           MeshBuilder::at(rect.at(wall + (end * 0.065), 0.32), z - 0.32),
                           MeshBuilder::at(rect.at(wall + (end * 0.065), 0.32), z + 0.32),
                           MeshBuilder::at(rect.at(wall + (end * 0.065), -0.32), z + 0.32), u * end, style_.glass,
                           building_glass_slot);
            }
        }
        ridgeCap(at(-a - 0.02, 0.0, ridge), at(a + 0.02, 0.0, ridge), Vec3::UnitZ(), 0.16);
        gutters(rect, low, false, none);
        chimney(rect, [&](const Vec2 &p) { return ridge - (std::abs((p - rect.center).dot(v2)) * slope); });
    }

    /// Four faces rising to a ridge along the long axis, a pyramid over a square; `wing` is its index among the
    /// footprint's wings, whose roofs its gutters stop under.
    void hipped(const Rect &rect, bool with_chimney = true, Option<usize> wing = none) {
        const f64 slope = std::tan(style_.pitch);
        const f64 eave = eave_overhang;
        const f64 thick = roof_thickness;
        const f64 a = rect.half_long + eave;
        const f64 b = rect.half_short + eave;
        const f64 ridge = top_ + (rect.half_short * slope);
        const f64 low = top_ - (eave * slope);
        const f64 half_ridge = rect.half_long - rect.half_short;
        const auto at = [&](f64 along, f64 side, f64 z) { return MeshBuilder::at(rect.at(along, side), z); };
        const Vec3 u(rect.axis.x(), rect.axis.y(), 0.0);
        const Vec2 v2 = rect.across();
        const Vec3 v(v2.x(), v2.y(), 0.0);
        const bool point = half_ridge < 0.05;
        for (const f64 side : {-1.0, 1.0}) {
            const Vec3 up = ((v * side * slope) + Vec3::UnitZ()).normalized();
            std::vector<Vec3> face{at(-a, side * b, low), at(a, side * b, low), at(half_ridge, 0.0, ridge)};
            if (!point) {
                face.push_back(at(-half_ridge, 0.0, ridge));
            }
            mesh_.face(face, up, style_.roof, building_roof_slot);
            fascia(at(-a, side * b, low), at(a, side * b, low), v * side, thick);
            const Vec3 end_up = ((u * side * slope) + Vec3::UnitZ()).normalized();
            mesh_.face({at(side * a, -b, low), at(side * a, b, low), at(side * std::max(half_ridge, 0.0), 0.0, ridge)},
                       end_up, style_.roof, building_roof_slot);
            fascia(at(side * a, -b, low), at(side * a, b, low), u * side, thick);
        }
        mesh_.face({at(-a, -b, low - thick), at(a, -b, low - thick), at(a, b, low - thick), at(-a, b, low - thick)},
                   -Vec3::UnitZ(), style_.trim);
        if (!point) {
            ridgeCap(at(-half_ridge - 0.05, 0.0, ridge), at(half_ridge + 0.05, 0.0, ridge), Vec3::UnitZ(), 0.16);
        }
        // The hips, from the ridge's ends down to the eaves' corners, between faces sloping along both axes.
        for (const f64 end : {-1.0, 1.0}) {
            for (const f64 side : {-1.0, 1.0}) {
                const Vec3 up = ((v * side * slope) + (u * end * slope) + (2.0 * Vec3::UnitZ())).normalized();
                ridgeCap(at(end * std::max(half_ridge, 0.0), 0.0, ridge), at(end * a, side * b, low), up, 0.13);
            }
        }
        gutters(rect, low, true, wing);
        if (!with_chimney) {
            return;
        }
        chimney(rect, [&](const Vec2 &p) {
            const Vec2 d = p - rect.center;
            const f64 across = std::abs(d.dot(v2));
            const f64 along = std::max(std::abs(d.dot(rect.axis)) - half_ridge, 0.0);
            return ridge - (std::max(across, along) * slope);
        });
    }

    /// A brick chimney rising past the roof whose height `roof_at` gives, off the ridge toward one end.
    template <typename RoofAt> void chimney(const Rect &rect, RoofAt roof_at) {
        if (!style_.chimney || rect.half_long < 2.0) {
            return;
        }
        const f64 along = (rng_.chance(0.5) ? -1.0 : 1.0) * 0.55 * rect.half_long;
        const Vec2 at = rect.at(along, 0.4 * rect.half_short);
        const f64 roof = roof_at(at);
        const Color brick(0.72F, 0.42F, 0.33F);
        mesh_.box(at, rect.axis, 0.32, 0.32, top_, roof + 0.9, brick, building_stone_slot);
        mesh_.box(at, rect.axis, 0.38, 0.38, roof + 0.9, roof + 1.02, shade(brick, 0.7F));
    }

    /// Glass walls between white posts and rails, under a row of glass gables across the long axis (a Venlo
    /// greenhouse), its spans about 6.4 m wide.
    void greenhouse(const Rect &rect, RoofKind roof) {
        const Color &frame = style_.wall;
        // The walls are diffusing film: as mirror-like glass they reflect the dark ground and read as black boxes.
        const Color film(0.86F, 0.93F, 0.92F);
        for (usize i = 0; i < ring_.size(); ++i) {
            const Vec2 &p0 = ring_[i];
            const Vec2 &p1 = ring_[(i + 1) % ring_.size()];
            const f64 length = (p1 - p0).norm();
            if (length < epsilon) {
                continue;
            }
            const Vec2 t = (p1 - p0) / length;
            const Vec2 n = outward(p1 - p0);
            mesh_.quad(MeshBuilder::at(p0, floor_), MeshBuilder::at(p1, floor_), MeshBuilder::at(p1, top_),
                       MeshBuilder::at(p0, top_), Vec3(n.x(), n.y(), 0.0), film);
            const auto posts = static_cast<u32>(std::max(1.0, std::round(length / 3.0)));
            for (u32 post = 0; post <= posts; ++post) {
                mesh_.box(p0 + (t * (length * post / posts)), t, 0.05, 0.05, floor_, top_, frame);
            }
            for (const f64 z : {floor_ + 0.9, top_ - 0.08}) {
                mesh_.box(0.5 * (p0 + p1), t, 0.5 * length, 0.05, z, z + 0.08, frame);
            }
            if (isFront(i)) {
                mesh_.box(0.5 * (p0 + p1) + (n * (0.04 - (0.5 * sunk))), t, 0.9, 0.04 + (0.5 * sunk), floor_,
                          floor_ + 2.3, frame);
            }
        }
        if (roof != RoofKind::Spans) {
            mesh_.prism(ring_, top_, top_ + 0.05, style_.glass, true, false, false, building_glass_slot);
            return;
        }
        const f64 slope = std::tan(style_.pitch);
        const f64 width = 2.0 * rect.half_short;
        const auto spans = static_cast<u32>(std::max(1.0, std::round(width / 6.4)));
        const f64 span = width / spans;
        const f64 rise = 0.5 * span * slope;
        const Vec2 v2 = rect.across();
        const Vec3 v(v2.x(), v2.y(), 0.0);
        const Vec3 u(rect.axis.x(), rect.axis.y(), 0.0);
        const f64 a = rect.half_long;
        const auto at = [&](f64 along, f64 side, f64 z) { return MeshBuilder::at(rect.at(along, side), z); };
        for (u32 s = 0; s < spans; ++s) {
            const f64 s0 = -rect.half_short + (s * span);
            const f64 s1 = s0 + span;
            const f64 mid = 0.5 * (s0 + s1);
            mesh_.quad(at(-a, s0, top_), at(a, s0, top_), at(a, mid, top_ + rise), at(-a, mid, top_ + rise),
                       ((-v * slope) + Vec3::UnitZ()).normalized(), style_.glass, building_glass_slot);
            mesh_.quad(at(-a, s1, top_), at(a, s1, top_), at(a, mid, top_ + rise), at(-a, mid, top_ + rise),
                       ((v * slope) + Vec3::UnitZ()).normalized(), style_.glass, building_glass_slot);
            for (const f64 end : {-1.0, 1.0}) {
                mesh_.face({at(end * a, s0, top_), at(end * a, s1, top_), at(end * a, mid, top_ + rise)}, u * end,
                           style_.glass, building_glass_slot);
            }
            mesh_.box(rect.at(0.0, mid), rect.axis, a, 0.06, top_ + rise - 0.04, top_ + rise + 0.06, frame);
            mesh_.box(rect.at(0.0, s1), rect.axis, a, 0.1, top_ - 0.02, top_ + 0.08, frame);
        }
    }

    /// How far inside the lot's edge a fence of `kind` runs, so a hedge's leaves stay on the lot.
    static f64 lotInset(LotFence kind) { return kind == LotFence::Hedge ? 0.45 : 0.25; }

    bool inLot(const Vec2 &p, f64 margin) const {
        const BuildingLot &lot = *shape_.lot;
        return p.x() >= lot.min.x() + margin && p.x() <= lot.max.x() - margin && p.y() >= lot.min.y() + margin &&
               p.y() <= lot.max.y() - margin;
    }

    /// Whether `p` lies outside the walls and at least `margin` from them.
    bool clearOfHouse(const Vec2 &p, f64 margin) const {
        if (contains(ring_, p)) {
            return false;
        }
        for (usize i = 0; i < ring_.size(); ++i) {
            const Vec2 &a = ring_[i];
            const Vec2 d = ring_[(i + 1) % ring_.size()] - a;
            const f64 s = std::clamp((p - a).dot(d) / std::max(d.squaredNorm(), epsilon), 0.0, 1.0);
            if ((p - (a + (d * s))).norm() < margin) {
                return false;
            }
        }
        return true;
    }

    /// A fence or hedge from `a` to `b` facing `out`: lot_kit.py's 2 m sections stretched to split the run evenly,
    /// a picket fence's with a post at every joint, which `posts` collects so runs meeting at a corner share one.
    void fenceRun(const Vec2 &a, const Vec2 &b, const Vec2 &out, LotFence kind, const Option<Color> &tint,
                  std::vector<Vec2> &posts) {
        const f64 length = (b - a).norm();
        if (kind == LotFence::None || length < 0.6) {
            return;
        }
        const Vec2 d = (b - a) / length;
        const auto pieces = static_cast<u32>(std::max(1.0, std::round(length / lot_section)));
        const f64 piece = length / pieces;
        for (u32 k = 0; k < pieces; ++k) {
            const Vec3 at = MeshBuilder::at(a + (d * ((k + 0.5) * piece)), 0.0);
            if (kind == LotFence::Picket) {
                place(BuildingModule::LotFence, at, out, Vec3(piece / lot_section, 1.0, 1.0), tint, 0.5 * piece);
            } else {
                // A touch longer than its share, so the rounded ends of neighbouring sections close up.
                place(BuildingModule::LotHedge, at, out, Vec3(1.05 * piece / lot_section, 1.0, 1.0), none, 0.5 * piece);
            }
        }
        if (kind != LotFence::Picket) {
            return;
        }
        for (u32 k = 0; k <= pieces; ++k) {
            const Vec2 p = a + (d * (k * piece));
            if (std::none_of(posts.begin(), posts.end(), [&](const Vec2 &q) { return (q - p).norm() < 0.2; })) {
                posts.push_back(p);
            }
        }
    }

    /// Dresses the lot around a house: fences or hedges along its fenced sides, a gate and stepping stones from the
    /// front door's steps to where the path meets the front fence, flower beds along the front wall, shrubs in the
    /// front corners, a mailbox by the gate, bins beside the house and a tree in the back garden.
    void dressLot() {
        if (!shape_.lot || shape_.kind != BuildingKind::House) {
            return;
        }
        const BuildingLot &lot = *shape_.lot;
        // A stream of its own, so dressing a lot leaves the house it surrounds as it was.
        Rng rng(shape_.seed ^ 0x6c6f74ULL);
        const std::array<Vec2, 4> corners{Vec2(lot.min.x(), lot.min.y()), Vec2(lot.max.x(), lot.min.y()),
                                          Vec2(lot.max.x(), lot.max.y()), Vec2(lot.min.x(), lot.max.y())};
        const std::array<Vec2, 4> normals{-Vec2::UnitY(), Vec2::UnitX(), Vec2::UnitY(), -Vec2::UnitX()};
        Vec2 facing = Vec2::Zero();
        if (door_) {
            facing = door_->n;
        } else if (front_) {
            facing = outward(ring_[(*front_ + 1) % ring_.size()] - ring_[*front_]);
        }
        Option<usize> front_side;
        if (facing.squaredNorm() > 0.0) {
            usize best = 0;
            for (usize i = 1; i < 4; ++i) {
                if (normals[i].dot(facing) > normals[best].dot(facing)) {
                    best = i;
                }
            }
            front_side = best;
        }
        const auto kindOf = [&](usize side) {
            if ((lot.sides & (1U << side)) == 0U) {
                return LotFence::None;
            }
            return front_side && *front_side == side ? lot.front : lot.rest;
        };
        const Option<Color> fence_tint = rng.chance(0.35) ? Option<Color>(style_.accent) : none;

        // Where the path from the door's steps meets the front side's fence line.
        Option<Vec2> gate;
        Vec2 path_start = Vec2::Zero();
        Vec2 path_end = Vec2::Zero();
        if (door_ && front_side) {
            const usize s = *front_side;
            path_start = door_->at() + (door_->n * (door_reach_ + 0.35));
            const f64 rate = door_->n.dot(normals[s]);
            const f64 line = corners[s].dot(normals[s]) - lotInset(kindOf(s));
            const f64 reach = (line - path_start.dot(normals[s])) / std::max(rate, epsilon);
            if (rate > 0.3 && reach > 0.3) {
                path_end = path_start + (door_->n * reach);
                const Vec2 along = (corners[(s + 1) % 4] - corners[s]).normalized();
                const f64 u = (path_end - corners[s]).dot(along);
                if (u > lot_gate_gap && u < (corners[(s + 1) % 4] - corners[s]).norm() - lot_gate_gap) {
                    gate = path_end;
                }
            }
        }

        std::vector<Vec2> posts;
        for (usize s = 0; s < 4; ++s) {
            const LotFence kind = kindOf(s);
            if (kind == LotFence::None) {
                continue;
            }
            const usize prev = (s + 3) % 4;
            const usize next = (s + 1) % 4;
            const Vec2 along = (corners[next] - corners[s]).normalized();
            const f64 inset = lotInset(kind);
            // Each end stops on the line of the side it meets, if that side is fenced; hedges meeting at a corner
            // reach on through it so their ends close the corner.
            const auto endInset = [&](usize other) {
                const LotFence meets = kindOf(other);
                if (meets == LotFence::None) {
                    return inset;
                }
                return lotInset(meets) - (kind == LotFence::Hedge && meets == LotFence::Hedge ? 0.3 : 0.0);
            };
            const Vec2 a = corners[s] - (normals[s] * inset) + (along * endInset(prev));
            const Vec2 b = corners[next] - (normals[s] * inset) - (along * endInset(next));
            if (gate && front_side && *front_side == s) {
                const f64 u = (*gate - a).dot(along);
                const f64 half = kind == LotFence::Hedge ? 0.75 : 0.5 * lot_gate_gap;
                fenceRun(a, a + (along * (u - half)), normals[s], kind, fence_tint, posts);
                fenceRun(a + (along * (u + half)), b, normals[s], kind, fence_tint, posts);
                if (kind == LotFence::Picket) {
                    place(BuildingModule::LotGate, MeshBuilder::at(*gate, 0.0), normals[s], Vec3::Ones(), fence_tint,
                          0.5);
                }
            } else {
                fenceRun(a, b, normals[s], kind, fence_tint, posts);
            }
        }
        for (const Vec2 &p : posts) {
            place(BuildingModule::LotFencePost, MeshBuilder::at(p, 0.0),
                  facing.squaredNorm() > 0.0 ? facing : normals[0], Vec3::Ones(), fence_tint, 0.0);
        }
        if (!door_ || !front_side) {
            return;
        }
        const Door &door = *door_;
        const Vec2 &front_normal = normals[*front_side];
        const Vec2 front_along = (corners[(*front_side + 1) % 4] - corners[*front_side]).normalized();

        // Stepping stones, a stride apart, each turned and nudged a little off the line.
        if (path_end != path_start) {
            const f64 length = (path_end - path_start).norm() - 0.3;
            const auto stones = static_cast<u32>(std::max(0.0, std::floor(length / 0.62)) + 1.0);
            for (u32 k = 0; length > 0.0 && k < stones; ++k) {
                const f64 turn = rng.range(-0.6, 0.6);
                const Vec2 out(std::cos(turn) * door.n.x() - std::sin(turn) * door.n.y(),
                               std::sin(turn) * door.n.x() + std::cos(turn) * door.n.y());
                const Vec2 at = path_start + (door.n * (k * 0.62)) + (door.t * rng.range(-0.07, 0.07));
                place(BuildingModule::LotStone, MeshBuilder::at(at, 0.0), out, Vec3::Constant(rng.range(0.9, 1.1)),
                      none, 0.0);
            }
        }

        // Beds along the front wall either side of the entrance, clear of the corners' downpipes.
        if (rng.chance(0.75)) {
            const BuildingModule bed =
                rng.chance(0.5) ? BuildingModule::LotFlowerBedWarm : BuildingModule::LotFlowerBedCool;
            for (const auto &[x0, x1] : {std::pair{0.75, door.mid - door_clear_ - 0.15},
                                         std::pair{door.mid + door_clear_ + 0.15, door.length - 0.75}}) {
                const f64 span = std::min(x1 - x0, 4.0);
                if (span < 1.2) {
                    continue;
                }
                const f64 start = x0 < door.mid ? x1 - span : x0;
                const auto pieces = static_cast<u32>(std::max(1.0, std::round(span / lot_section)));
                const f64 piece = span / pieces;
                for (u32 k = 0; k < pieces; ++k) {
                    const Vec2 at = door.p0 + (door.t * (start + ((k + 0.5) * piece))) + (door.n * 0.62);
                    if (inLot(at, 0.6)) {
                        place(bed, MeshBuilder::at(at, 0.0), door.n, Vec3(piece / lot_section, 1.0, 1.0), none,
                              0.5 * piece);
                    }
                }
            }
        }

        // Clipped shrubs inside the front fence's corners.
        const f64 front_inset = lotInset(kindOf(*front_side));
        for (const usize end : {*front_side, (*front_side + 1) % 4}) {
            const Vec2 toward = end == *front_side ? front_along : Vec2(-front_along);
            const Vec2 at = corners[end] - (front_normal * (front_inset + 0.75)) + (toward * 0.95);
            if (rng.chance(0.7) && clearOfHouse(at, 1.0) && (!gate || (at - *gate).norm() > 1.6)) {
                place(BuildingModule::LotShrub, MeshBuilder::at(at, 0.0), front_normal,
                      Vec3::Constant(rng.range(0.85, 1.1)), none, 0.0);
            }
        }

        // A mailbox just inside the fence beside the gate.
        if (gate && rng.chance(0.85)) {
            const f64 side = rng.chance(0.5) ? 1.0 : -1.0;
            const Vec2 at = *gate + (front_along * (side * ((0.5 * lot_gate_gap) + 0.45))) - (front_normal * 0.3);
            if (inLot(at, 0.1)) {
                place(BuildingModule::LotMailbox, MeshBuilder::at(at, 0.0), front_normal, Vec3::Ones(), style_.accent,
                      0.0);
            }
        }

        // Bins against the house beside its front corner, on the side with more room.
        if (rng.chance(0.65)) {
            const std::array<std::pair<Vec2, Vec2>, 2> ends{
                {{door.p0, -door.t}, {door.p0 + (door.t * door.length), door.t}}};
            const auto room = [&](const std::pair<Vec2, Vec2> &end) {
                f64 reach = 0.0;
                while (reach < 4.0 && inLot(end.first + (end.second * (reach + 0.5)), 0.3)) {
                    reach += 0.5;
                }
                return reach;
            };
            const auto &[corner, out] = room(ends[0]) >= room(ends[1]) ? ends[0] : ends[1];
            const Vec2 at = corner + (out * 0.85) - (door.n * 0.8);
            if (room({corner, out}) >= 1.5 && inLot(at, 0.4) && clearOfHouse(at, 0.6)) {
                place(BuildingModule::LotBins, MeshBuilder::at(at, 0.0), door.n, Vec3::Ones(), none, 0.6);
            }
        }

        // A tree in the back garden, when it is deep enough.
        const usize back = (*front_side + 2) % 4;
        f64 house_back = -std::numeric_limits<f64>::infinity();
        for (const Vec2 &p : ring_) {
            house_back = std::max(house_back, p.dot(normals[back]));
        }
        const f64 depth = corners[back].dot(normals[back]) - house_back;
        if (depth >= 4.5 && rng.chance(0.7)) {
            const Vec2 back_along = (corners[(back + 1) % 4] - corners[back]).normalized();
            const f64 width = (corners[(back + 1) % 4] - corners[back]).norm();
            const Vec2 at =
                corners[back] + (back_along * (width * rng.range(0.25, 0.75))) - (normals[back] * (0.45 * depth));
            if (clearOfHouse(at, 2.0)) {
                place(BuildingModule::LotTree, MeshBuilder::at(at, 0.0), normals[back],
                      Vec3::Constant(rng.range(0.5, 0.68)), none, 0.0);
            }
        }
    }

    /// The front door the facade cut: `mid` along the front wall from `p0`, which runs along `t` with `n` out of it.
    struct Door {
        Vec2 p0;
        Vec2 t;
        Vec2 n;
        f64 length;
        f64 mid;
        Vec2 at() const { return p0 + (t * mid); }
    };

    const BuildingShape &shape_;
    MeshBuilder &mesh_;
    Rng rng_;
    Style style_;
    std::vector<Vec2> ring_;
    Option<u32> front_;
    /// Per ring point after roundCorners(): the outward normal its rounded corner shades with there; and per ring
    /// edge whether it is a corner strip.
    std::vector<Vec2> corner_normals_;
    std::vector<bool> arc_;
    /// The rectangles an orthogonal footprint roofs as; empty for one roofed whole.
    std::vector<Rect> wings_;
    f64 floor_{};
    f64 top_{};
    /// The height a front entrance stays below, under the gutter of an eave over the door.
    f64 entrance_ceiling_{std::numeric_limits<f64>::infinity()};
    bool porched_{};
    Option<Door> door_;
    /// How far out of the wall the front door's steps reach, and how far either way along it its entrance stands.
    f64 door_reach_{};
    f64 door_clear_{1.0};
    std::vector<BuildingPart> parts_;

public:
    std::vector<BuildingPart> takeParts() && { return std::move(parts_); }
};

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

} // namespace

Result<BuildingShape, std::string> decodeBuilding(std::string_view payload) {
    PayloadReader reader(payload);
    const auto version = reader.read<i32>();
    if (!version || *version != building_payload_version) {
        return Err(std::string("the building payload is not version ") + std::to_string(building_payload_version));
    }
    const auto kind = reader.read<u8>();
    const auto levels = reader.read<u8>();
    const auto roof = reader.read<u8>();
    const auto front = reader.read<u8>();
    const auto seed = reader.read<u32>();
    const auto count = reader.read<i32>();
    if (!kind || !levels || !roof || !front || !seed || !count) {
        return Err(std::string("the building payload is cut short"));
    }
    if (*kind > static_cast<u8>(BuildingKind::Shed) || *roof > static_cast<u8>(RoofKind::Spans) || *levels == 0) {
        return Err(std::string("the building payload has no such kind, roof or levels"));
    }
    if (*count < 6 || *count % 2 != 0) {
        return Err(std::string("the building footprint is not three or more points"));
    }
    BuildingShape shape;
    shape.kind = static_cast<BuildingKind>(*kind);
    shape.levels = *levels;
    shape.roof = static_cast<RoofKind>(*roof);
    shape.seed = *seed;
    for (i32 i = 0; i < *count / 2; ++i) {
        const auto x = reader.read<f32>();
        const auto y = reader.read<f32>();
        if (!x || !y || !std::isfinite(*x) || !std::isfinite(*y)) {
            return Err(std::string("the building footprint is cut short or not finite"));
        }
        shape.ring.emplace_back(*x, *y);
    }
    const auto lot_count = reader.read<i32>();
    if (!lot_count || (*lot_count != 0 && *lot_count != 4)) {
        return Err(std::string("the building's lot is not empty or a rectangle"));
    }
    std::array<f32, 4> lot{};
    for (i32 i = 0; i < *lot_count; ++i) {
        const auto value = reader.read<f32>();
        if (!value || !std::isfinite(*value)) {
            return Err(std::string("the building's lot is cut short or not finite"));
        }
        lot[i] = *value;
    }
    const auto front_fence = reader.read<u8>();
    const auto rest_fence = reader.read<u8>();
    const auto sides = reader.read<u8>();
    if (!front_fence || !rest_fence || !sides) {
        return Err(std::string("the building's lot is cut short"));
    }
    if (*front_fence > static_cast<u8>(LotFence::Hedge) || *rest_fence > static_cast<u8>(LotFence::Hedge) ||
        *sides > 0xFU) {
        return Err(std::string("the building's lot has no such fence or side"));
    }
    if (*lot_count == 4) {
        if (!(lot[0] < lot[2] && lot[1] < lot[3])) {
            return Err(std::string("the building's lot is an empty rectangle"));
        }
        shape.lot = BuildingLot{Eigen::Vector2d(lot[0], lot[1]), Eigen::Vector2d(lot[2], lot[3]),
                                static_cast<LotFence>(*front_fence), static_cast<LotFence>(*rest_fence), *sides};
    }
    if (!reader.done()) {
        return Err(std::string("the building payload has trailing bytes"));
    }
    if (*front != no_front) {
        if (*front >= shape.ring.size()) {
            return Err(std::string("the building's front is not one of its edges"));
        }
        shape.front = *front;
    }
    return Ok(std::move(shape));
}

Result<BuildingModel, std::string> buildingModel(const BuildingShape &shape) {
    if (shape.ring.size() < 3 || shape.levels == 0) {
        return Err(std::string("a building needs a footprint of three or more points and a level"));
    }
    BuildingShape counterclockwise = shape;
    if (signedArea(shape.ring) < 0.0) {
        std::reverse(counterclockwise.ring.begin(), counterclockwise.ring.end());
        if (shape.front) {
            // Reversed, the edge from point i to i + 1 runs from n - 2 - i to n - 1 - i.
            counterclockwise.front = static_cast<u32>(shape.ring.size() - 2 - *shape.front + shape.ring.size()) %
                                     static_cast<u32>(shape.ring.size());
        }
    }
    if (signedArea(counterclockwise.ring) < 1.0) {
        return Err(std::string("the building footprint encloses under a square meter"));
    }
    MeshBuilder mesh;
    Grammar grammar(counterclockwise, mesh);
    grammar.grow();
    auto built = std::move(mesh).finish();
    if (!built) {
        return Err(std::move(built).unwrap_err());
    }
    return Ok(BuildingModel{std::move(built).unwrap(), std::move(grammar).takeParts()});
}

} // namespace pcg
} // namespace vernon

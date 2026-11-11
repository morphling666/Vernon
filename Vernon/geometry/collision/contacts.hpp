#ifndef VERNON_GEOMETRY_COLLISION_CONTACTS_HPP
#define VERNON_GEOMETRY_COLLISION_CONTACTS_HPP

#include "geometry/collision/collide.hpp"
#include "geometry/collision/contact_manifold.hpp"
#include "geometry/common/heightmap.hpp"
#include "geometry/common/triangle_mesh.hpp"

namespace vernon::geometry {

// `contacts(a, pose_a, b, pose_b, max_distance)` is every contact manifold between A and B closer than `max_distance`,
// in the world; `contacts(a, b, b_in_a, max_distance)` is the same in A's frame. A convex pair or a plane and a convex
// shape touch in at most one manifold; a triangle mesh or heightmap in one per direction its touching triangles face.
// Two surfaces (planes, meshes, heightmaps) never collide. See specs/geometry/design.md, "Contact manifolds".

namespace contact_detail {

using Vec3 = Eigen::Vector3d;

/// \brief Newell's normal, unnormalized: it is twice the area long for a planar polygon
inline Vec3 polygonNormal(const std::vector<Vec3> &polygon) {
    Vec3 normal = Vec3::Zero();
    for (usize i = 0; i < polygon.size(); ++i) {
        normal += polygon[i].cross(polygon[(i + 1) % polygon.size()]);
    }
    return normal;
}

inline double diameter(const std::vector<Vec3> &a, const std::vector<Vec3> &b) {
    AxisAlignedBound3d bound(a.begin(), a.end());
    for (const Vec3 &point : b) {
        bound.Union(point);
    }
    return bound.sizes().norm();
}

/// \brief the vertex, then the edge, the point lies on within `tolerance`, else the face itself
inline Option<Feature> classify(const SupportingFace<double> &face, const Vec3 &point, double tolerance) {
    const usize count = face.vertices.size();
    for (usize i = 0; i < count; ++i) {
        if ((point - face.vertices[i]).norm() <= tolerance) {
            return face.vertex_features[i];
        }
    }
    const usize edges = count == 2 ? 1 : count;
    for (usize i = 0; i < edges; ++i) {
        const LineSegment<double, 3> edge(face.vertices[i], face.vertices[(i + 1) % count]);
        if ((edge.closestPointOnSegment(point) - point).norm() <= tolerance) {
            return face.edge_features[i];
        }
    }
    return count == 2 ? face.edge_features[0] : face.feature;
}

/// \brief the part of a polygon, segment or point where `side.dot(p - origin) <= 0`
inline std::vector<Vec3> clip(const std::vector<Vec3> &polygon, const Vec3 &origin, const Vec3 &side) {
    const auto offset = [&](const Vec3 &point) { return side.dot(point - origin); };
    const auto cut = [&](const Vec3 &from, const Vec3 &to) {
        const double f = offset(from);
        const double t = offset(to);
        return Vec3(from + ((to - from) * (f / (f - t))));
    };
    std::vector<Vec3> kept;
    if (polygon.size() <= 2) {
        const Vec3 &first = polygon.front();
        const Vec3 &last = polygon.back();
        const bool first_in = offset(first) <= 0;
        const bool last_in = offset(last) <= 0;
        if (first_in) {
            kept.push_back(first);
        }
        if (polygon.size() == 2 && first_in != last_in) {
            kept.push_back(cut(first, last));
        }
        if (polygon.size() == 2 && last_in) {
            kept.push_back(last);
        }
        return kept;
    }
    for (usize i = 0; i < polygon.size(); ++i) {
        const Vec3 &from = polygon[i];
        const Vec3 &to = polygon[(i + 1) % polygon.size()];
        const bool from_in = offset(from) <= 0;
        if (from_in) {
            kept.push_back(from);
        }
        if (from_in != (offset(to) <= 0)) {
            kept.push_back(cut(from, to));
        }
    }
    return kept;
}

/// \brief The points of `face_incident` clipped to the side planes of `face_reference` and projected onto its plane
/// along the normal. The reference is the face more aligned with the normal; a segment against a segment clips to
/// the planes through the reference's ends.
inline void clipFaces(const Vec3 &normal, const SupportingFace<double> &face_a, const SupportingFace<double> &face_b,
                      double margin_a, double margin_b, double max_distance, std::vector<ContactPoint<double>> &out) {
    const bool polygon_a = face_a.vertices.size() >= 3;
    const bool polygon_b = face_b.vertices.size() >= 3;
    const Vec3 normal_a = polygon_a ? polygonNormal(face_a.vertices).normalized() : normal;
    const Vec3 normal_b = polygon_b ? polygonNormal(face_b.vertices).normalized() : normal;
    bool reference_is_a = polygon_a || !polygon_b;
    if (polygon_a && polygon_b) {
        reference_is_a = std::abs(normal_a.dot(normal)) >= std::abs(normal_b.dot(normal));
    }
    const SupportingFace<double> &reference = reference_is_a ? face_a : face_b;
    const SupportingFace<double> &incident = reference_is_a ? face_b : face_a;
    const Vec3 plane = reference_is_a ? normal_a : normal_b;
    const double alignment = plane.dot(normal);
    if (std::abs(alignment) < 1e-6) {
        return;
    }
    const double tolerance = 1e-6 * std::max(diameter(face_a.vertices, face_b.vertices), 1e-12);

    std::vector<Vec3> clipped = incident.vertices;
    const std::vector<Vec3> &corners = reference.vertices;
    if (corners.size() >= 3) {
        Vec3 centroid = Vec3::Zero();
        for (const Vec3 &corner : corners) {
            centroid += corner / static_cast<double>(corners.size());
        }
        // The side planes hold the normal, as Jolt's do, so a kept point projects along the normal into the face:
        // with planes square to a tilted face it would land past the face and deeper than the shapes reach.
        for (usize i = 0; i < corners.size() && !clipped.empty(); ++i) {
            Vec3 side = (corners[(i + 1) % corners.size()] - corners[i]).cross(normal);
            if (side.dot(centroid - corners[i]) > 0) {
                side = -side;
            }
            clipped = clip(clipped, corners[i], side);
        }
    } else {
        // Skew segments touch at one point, the deepest; only segments parallel across the normal touch along a
        // stretch, within the angle at which a segment is the face across the normal.
        constexpr double parallel_sine = 0.1;
        Vec3 along = corners[1] - corners[0];
        along -= normal * normal.dot(along);
        Vec3 incident_along = clipped.back() - clipped.front();
        incident_along -= normal * normal.dot(incident_along);
        if (along.cross(incident_along).norm() > parallel_sine * along.norm() * incident_along.norm()) {
            return;
        }
        if (along.norm() > tolerance) {
            clipped = clip(clip(clipped, corners[0], -along), corners[1], along);
        }
    }
    for (const Vec3 &point : clipped) {
        const double t = (corners[0] - point).dot(plane) / alignment;
        const Vec3 on_reference = point + (t * normal);
        const Vec3 &on_a = reference_is_a ? on_reference : point;
        const Vec3 &on_b = reference_is_a ? point : on_reference;
        const double distance = (reference_is_a ? t : -t) - margin_a - margin_b;
        if (distance <= max_distance) {
            out.push_back({on_a - (margin_a * normal), on_b + (margin_b * normal), distance,
                           classify(face_a, on_a, tolerance), classify(face_b, on_b, tolerance)});
        }
    }
}

/// \brief Keeps the deepest point, the one farthest from it, then the two spanning the largest area on either side
/// of the line between them (Jolt's `PruneContactPoints`, without its rotation weighting).
inline void reduce(ContactManifold<double> &manifold) {
    std::vector<ContactPoint<double>> &points = manifold.points;
    if (points.size() <= ContactManifold<double>::max_points) {
        return;
    }
    const Vec3 &n = manifold.normal;
    const auto flat = [&](const ContactPoint<double> &point) {
        return Vec3(point.witness_b - (n * n.dot(point.witness_b)));
    };
    usize deepest = 0;
    for (usize i = 1; i < points.size(); ++i) {
        if (points[i].distance < points[deepest].distance) {
            deepest = i;
        }
    }
    const Vec3 origin = flat(points[deepest]);
    usize far = deepest;
    for (usize i = 0; i < points.size(); ++i) {
        if ((flat(points[i]) - origin).squaredNorm() > (flat(points[far]) - origin).squaredNorm()) {
            far = i;
        }
    }
    const Vec3 line = flat(points[far]) - origin;
    const auto area = [&](usize i) { return line.cross(flat(points[i]) - origin).dot(n); };
    Option<usize> left;
    Option<usize> right;
    for (usize i = 0; i < points.size(); ++i) {
        if (i == deepest || i == far) {
            continue;
        }
        const double value = area(i);
        if (value > 0 && (!left || value > area(*left))) {
            left = i;
        }
        if (value < 0 && (!right || value < area(*right))) {
            right = i;
        }
    }
    std::vector<ContactPoint<double>> kept{points[deepest]};
    if (far != deepest) {
        kept.push_back(points[far]);
    }
    for (const Option<usize> &side : {left, right}) {
        if (side) {
            kept.push_back(points[*side]);
        }
    }
    points = std::move(kept);
}

/// \brief The manifold of a convex pair from its deepest contact and the faces each shape turns toward the other,
/// all in A's frame. The deepest contact joins the clipped points when none of them reaches as deep.
inline ContactManifold<double> manifold(const CollisionResult<double, 3> &found, const SupportingFace<double> &face_a,
                                        const SupportingFace<double> &face_b, double margin_a, double margin_b,
                                        double max_distance) {
    ContactManifold<double> result{found.normal, {}};
    if (face_a.vertices.size() >= 2 && face_b.vertices.size() >= 2) {
        clipFaces(found.normal, face_a, face_b, margin_a, margin_b, max_distance, result.points);
    }
    const double tolerance = 1e-6 * std::max(diameter(face_a.vertices, face_b.vertices), 1e-12);
    if (result.points.empty() || result.deepest() > found.distance + tolerance) {
        result.points.push_back({found.witness_a, found.witness_b, found.distance, found.feature_a, found.feature_b});
    }
    reduce(result);
    return result;
}

/// \brief Merges manifolds whose normals agree, so a shape lying across coplanar triangles gets one manifold. Points
/// the triangles share, such as a sphere's over their common edge, are kept once.
inline void merge(std::vector<ContactManifold<double>> &manifolds) {
    constexpr double same_normal = 0.9998;
    std::vector<ContactManifold<double>> merged;
    for (ContactManifold<double> &manifold : manifolds) {
        auto into = std::find_if(merged.begin(), merged.end(), [&](const ContactManifold<double> &existing) {
            return existing.normal.dot(manifold.normal) >= same_normal;
        });
        if (into == merged.end()) {
            merged.push_back(std::move(manifold));
            continue;
        }
        for (const ContactPoint<double> &point : manifold.points) {
            const bool known =
                std::any_of(into->points.begin(), into->points.end(), [&](const ContactPoint<double> &old) {
                    const double scale = std::max(1.0, old.witness_b.cwiseAbs().maxCoeff());
                    return (old.witness_b - point.witness_b).norm() <= 1e-6 * scale;
                });
            if (!known) {
                into->points.push_back(point);
            }
        }
        reduce(*into);
    }
    manifolds = std::move(merged);
}

/// \brief B's local bound in A's frame, grown by `reach`
template <typename B> AxisAlignedBound3d boundInA(const B &b, const RelativePose<3> &b_in_a, double reach) {
    const AxisAlignedBound3d local = b.aabb().template cast<double>();
    return AxisAlignedBound3d::fromCenter(b_in_a.point(local.center()),
                                          (b_in_a.rotation.cwiseAbs() * local.halfExtent()) + Vec3::Constant(reach));
}

/// \brief B's manifold against one triangle of a surface. A contact on an inactive edge or vertex takes the
/// triangle's normal instead, measured from B's point deepest along it.
template <typename T, typename B>
Option<ContactManifold<double>> triangleContact(const MeshTriangle<T> &triangle, const B &b,
                                                const RelativePose<3> &b_in_a, double max_distance) {
    using U = typename ConvexCore<B>::Scalar;
    CollisionResult<double, 3> found = collide(triangle, b, b_in_a);
    if (found.distance > max_distance) {
        return none;
    }
    decltype(auto) core = ConvexCore<B>::core(b);
    const auto placed = posed<U, 3>(core, b_in_a);
    const double margin = static_cast<double>(ConvexCore<B>::margin(b));
    if (found.feature_a && found.feature_a->kind != FeatureKind::Face && !triangle.active(*found.feature_a)) {
        const Vec3 normal = -triangle.normal().template cast<double>();
        const SupportPoint<double, 3> deepest = placed.support(normal);
        found.normal = normal;
        found.witness_b = deepest.pos + (margin * normal);
        found.distance = (triangle.corners[0].template cast<double>() - found.witness_b).dot(normal);
        found.witness_a = found.witness_b + (found.distance * normal);
        found.feature_a = triangle.face;
        found.feature_b = deepest.vertex ? core.feature({*deepest.vertex}, 1) : Option<Feature>(none);
        if (found.distance > max_distance) {
            return none;
        }
    }
    const auto local = posed<T, 3>(triangle, RelativePose<3>::identity());
    return manifold(found, local.supportingFace(-found.normal), placed.supportingFace(found.normal), 0, margin,
                    max_distance);
}

template <typename T, typename Surface, typename B>
std::vector<ContactManifold<double>> surfaceContacts(const Surface &surface, const B &b, const RelativePose<3> &b_in_a,
                                                     double max_distance) {
    std::vector<ContactManifold<double>> found;
    surface.forEachTriangle(boundInA(b, b_in_a, std::max(max_distance, 0.0)).template cast<T>(),
                            [&](const MeshTriangle<T> &triangle) {
                                if (auto manifold = triangleContact(triangle, b, b_in_a, max_distance)) {
                                    found.push_back(std::move(*manifold));
                                }
                            });
    merge(found);
    return found;
}

/// \brief B against A found in B's frame, as A against B in A's frame
inline std::vector<ContactManifold<double>> swapped(std::vector<ContactManifold<double>> b_against_a,
                                                    const RelativePose<3> &b_in_a) {
    for (ContactManifold<double> &manifold : b_against_a) {
        manifold = manifold.flipped();
        manifold.normal = b_in_a.vector(manifold.normal);
        for (ContactPoint<double> &point : manifold.points) {
            point.witness_a = b_in_a.point(point.witness_a);
            point.witness_b = b_in_a.point(point.witness_b);
        }
    }
    return b_against_a;
}

} // namespace contact_detail

template <typename A, typename B, typename = std::enable_if_t<is_convex_shape<A> && is_convex_shape<B>>>
std::vector<ContactManifold<double>> contacts(const A &a, const B &b, const RelativePose<3> &b_in_a,
                                              double max_distance) {
    using namespace contact_detail;
    const CollisionResult<double, 3> found = collide(a, b, b_in_a);
    if (found.distance > max_distance) {
        return {};
    }
    decltype(auto) core_a = ConvexCore<A>::core(a);
    decltype(auto) core_b = ConvexCore<B>::core(b);
    const auto placed_a = posed<typename ConvexCore<A>::Scalar, 3>(core_a, RelativePose<3>::identity());
    const auto placed_b = posed<typename ConvexCore<B>::Scalar, 3>(core_b, b_in_a);
    return {manifold(found, placed_a.supportingFace(-found.normal), placed_b.supportingFace(found.normal),
                     static_cast<double>(ConvexCore<A>::margin(a)), static_cast<double>(ConvexCore<B>::margin(b)),
                     max_distance)};
}

/// \brief The points of B's face turned toward the plane, each against the plane.
template <typename T, typename B, typename = std::enable_if_t<is_convex_shape<B>>>
std::vector<ContactManifold<double>> contacts(const PlaneSurface<T, 3> &a, const B &b, const RelativePose<3> &b_in_a,
                                              double max_distance) {
    using namespace contact_detail;
    const CollisionResult<double, 3> found = collide(a, b, b_in_a);
    if (found.distance > max_distance) {
        return {};
    }
    const Vec3 up = -found.normal;
    const double height = found.witness_a.dot(up);
    const double margin = static_cast<double>(ConvexCore<B>::margin(b));
    decltype(auto) core = ConvexCore<B>::core(b);
    const SupportingFace<double> face =
        posed<typename ConvexCore<B>::Scalar, 3>(core, b_in_a).supportingFace(found.normal);
    ContactManifold<double> result{found.normal, {}};
    for (usize i = 0; i < face.vertices.size(); ++i) {
        const Vec3 on_b = face.vertices[i] - (margin * up);
        const double distance = on_b.dot(up) - height;
        if (distance <= max_distance) {
            result.points.push_back({on_b - (distance * up), on_b, distance, none, face.vertex_features[i]});
        }
    }
    const double tolerance = 1e-6 * std::max(diameter(face.vertices, {}), 1e-12);
    if (result.points.empty() || result.deepest() > found.distance + tolerance) {
        result.points.push_back({found.witness_a, found.witness_b, found.distance, found.feature_a, found.feature_b});
    }
    reduce(result);
    return {result};
}

template <typename T, typename B, typename = std::enable_if_t<is_convex_shape<B>>>
std::vector<ContactManifold<double>> contacts(const TriangleMesh<T> &a, const B &b, const RelativePose<3> &b_in_a,
                                              double max_distance) {
    return contact_detail::surfaceContacts<T>(a, b, b_in_a, max_distance);
}

template <typename T, typename B, typename = std::enable_if_t<is_convex_shape<B>>>
std::vector<ContactManifold<double>> contacts(const Heightmap<T> &a, const B &b, const RelativePose<3> &b_in_a,
                                              double max_distance) {
    return contact_detail::surfaceContacts<T>(a, b, b_in_a, max_distance);
}

/// \brief a convex shape against a surface, found as the surface against the shape
template <typename A, typename Surface, typename = std::enable_if_t<is_convex_shape<A> && !is_convex_shape<Surface>>,
          typename = decltype(contacts(std::declval<const Surface &>(), std::declval<const A &>(),
                                       std::declval<const RelativePose<3> &>(), 0.0))>
std::vector<ContactManifold<double>> contacts(const A &a, const Surface &b, const RelativePose<3> &b_in_a,
                                              double max_distance) {
    return contact_detail::swapped(contacts(b, a, b_in_a.inverse(), max_distance), b_in_a);
}

/// \brief whether `contacts` takes shapes A and B
template <typename A, typename B, typename = void> struct Collidable : std::false_type {};
template <typename A, typename B>
struct Collidable<A, B,
                  std::void_t<decltype(contacts(std::declval<const A &>(), std::declval<const B &>(),
                                                std::declval<const RelativePose<3> &>(), 0.0))>> : std::true_type {};
template <typename A, typename B> inline constexpr bool is_collidable = Collidable<A, B>::value;

template <typename A, typename B, typename P, typename = std::enable_if_t<is_collidable<A, B>>>
std::vector<ContactManifold<P>> contacts(const A &a, const utils::RigidTransform<P, 3> &pose_a, const B &b,
                                         const utils::RigidTransform<P, 3> &pose_b, P max_distance = 0) {
    const std::vector<ContactManifold<double>> local =
        contacts(a, b, RelativePose<3>::between(pose_a, pose_b), static_cast<double>(max_distance));
    const Eigen::Matrix3d axes = pose_a.linear().template cast<double>();
    const Eigen::Vector3d origin = pose_a.translation().template cast<double>();
    std::vector<ContactManifold<P>> result;
    for (const ContactManifold<double> &manifold : local) {
        ContactManifold<P> placed{(axes * manifold.normal).template cast<P>(), {}};
        for (const ContactPoint<double> &point : manifold.points) {
            placed.points.push_back({((axes * point.witness_a) + origin).template cast<P>(),
                                     ((axes * point.witness_b) + origin).template cast<P>(),
                                     static_cast<P>(point.distance), point.feature_a, point.feature_b});
        }
        result.push_back(std::move(placed));
    }
    return result;
}

} // namespace vernon::geometry

#endif

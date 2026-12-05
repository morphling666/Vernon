#include "render/frame/cascaded_shadows.h"

#include "render/frame/frame_values.h"

#include <Eigen/LU>

#include <algorithm>
#include <cmath>

namespace vernon::render {
namespace {

// Radii are rounded up to this many world units so that a cascade's texel size is a short binary fraction.
constexpr f64 radius_quantum = 1.0 / 64.0;

ShadowBasis basisToward(const Eigen::Vector3d &toward_light) {
    const Eigen::Vector3d reference =
        std::abs(toward_light.y()) < 0.99 ? Eigen::Vector3d::UnitY() : Eigen::Vector3d::UnitX();
    ShadowBasis basis;
    basis.toward_light = toward_light;
    basis.right = reference.cross(toward_light).normalized();
    basis.up = toward_light.cross(basis.right);
    return basis;
}

/// The camera frustum in view space.
struct Frustum {
    std::array<Eigen::Vector3d, 4> near_corners;
    std::array<Eigen::Vector3d, 4> far_corners;
    Eigen::Vector3d near_center;
    Eigen::Vector3d far_center;
    Eigen::Vector3d forward;
    f64 near_depth{};
    f64 far_depth{};

    /// View depth is linear along every ray from a near corner to its far corner, perspective or orthographic.
    Eigen::Vector3d along(const Eigen::Vector3d &near, const Eigen::Vector3d &far, f64 depth) const {
        return near + ((far - near) * ((depth - near_depth) / (far_depth - near_depth)));
    }
};

Result<Frustum, std::string> unproject(const Eigen::Matrix4f &projection) {
    const Eigen::Matrix4d inverse = projection.cast<f64>().inverse();
    if (!inverse.allFinite()) {
        return Err(std::string("shadow cascades need an invertible projection"));
    }
    const auto point = [&](f64 x, f64 y, f64 z) -> Eigen::Vector3d {
        const Eigen::Vector4d clip = inverse * Eigen::Vector4d(x, y, z, 1.0);
        return clip.head<3>() / clip.w();
    };
    Frustum frustum;
    const std::array<std::array<f64, 2>, 4> corners{{{-1.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}}};
    for (usize corner = 0; corner < corners.size(); ++corner) {
        frustum.near_corners[corner] = point(corners[corner][0], corners[corner][1], 0.0);
        frustum.far_corners[corner] = point(corners[corner][0], corners[corner][1], 1.0);
    }
    frustum.near_center = point(0.0, 0.0, 0.0);
    frustum.far_center = point(0.0, 0.0, 1.0);
    const Eigen::Vector3d axis = frustum.far_center - frustum.near_center;
    if (!axis.allFinite() || axis.norm() == 0.0) {
        return Err(std::string("shadow cascades need a projection with a finite far plane"));
    }
    frustum.forward = axis.normalized();
    frustum.near_depth = frustum.near_center.dot(frustum.forward);
    frustum.far_depth = frustum.far_center.dot(frustum.forward);
    return Ok(frustum);
}

/// View-space sphere around the slice between two view depths, centered on the view axis. Its radius depends on the
/// projection and the depths only, so it does not change while the camera turns.
std::pair<Eigen::Vector3d, f64> boundingSphere(const Frustum &frustum, f64 begin, f64 end) {
    std::array<Eigen::Vector3d, 8> corners;
    for (usize corner = 0; corner < 4; ++corner) {
        corners[corner] = frustum.along(frustum.near_corners[corner], frustum.far_corners[corner], begin);
        corners[corner + 4] = frustum.along(frustum.near_corners[corner], frustum.far_corners[corner], end);
    }
    const Eigen::Vector3d axis_begin = frustum.along(frustum.near_center, frustum.far_center, begin);
    const Eigen::Vector3d axis_end = frustum.along(frustum.near_center, frustum.far_center, end);
    f64 begin_radius = 0.0;
    f64 end_radius = 0.0;
    for (usize corner = 0; corner < 4; ++corner) {
        begin_radius = std::max(begin_radius, (corners[corner] - axis_begin).norm());
        end_radius = std::max(end_radius, (corners[corner + 4] - axis_end).norm());
    }
    // The axis point equidistant from both corner rings, clamped into the slice for wide slices.
    const f64 length = (axis_end - axis_begin).norm();
    const f64 along = std::clamp(
        ((length * length) + (end_radius * end_radius) - (begin_radius * begin_radius)) / (2.0 * length), 0.0, length);
    const Eigen::Vector3d center = axis_begin + ((axis_end - axis_begin) * (along / length));
    f64 radius = 0.0;
    for (const Eigen::Vector3d &corner : corners) {
        radius = std::max(radius, (corner - center).norm());
    }
    return {center, std::ceil(radius / radius_quantum) * radius_quantum};
}

/// The caster and receiver matrices of a cascade's box, from `near` toward the light to `radius` away from it.
void project(const ShadowBasis &basis, const Eigen::Vector3d &camera, ShadowCascade &cascade) {
    const f64 radius = cascade.radius;
    // Camera-relative positions skip the planet-scale camera: only its small offset from the box enters f32.
    const Eigen::Vector3d offset = camera - cascade.center;
    // Light depth d = toward_light . p + offset maps near to clip depth 0 and -radius to 1.
    const f64 depth_scale = -1.0 / (cascade.near + radius);
    const f64 depth_bias = cascade.near / (cascade.near + radius);
    Eigen::Matrix4d caster = Eigen::Matrix4d::Zero();
    caster.block<1, 3>(0, 0) = basis.right.transpose() / radius;
    caster(0, 3) = offset.dot(basis.right) / radius;
    caster.block<1, 3>(1, 0) = basis.up.transpose() / radius;
    caster(1, 3) = offset.dot(basis.up) / radius;
    caster.block<1, 3>(2, 0) = basis.toward_light.transpose() * depth_scale;
    caster(2, 3) = (offset.dot(basis.toward_light) * depth_scale) + depth_bias;
    caster(3, 3) = 1.0;
    const f64 half = cascade.resolution / 2.0;
    Eigen::Matrix4d texels = Eigen::Matrix4d::Identity();
    texels(0, 0) = half;
    texels(0, 3) = cascade.tile[0] + half;
    // The shadow pass rasterizes normalized device y = +1 into the tile's first row, as VernonDSL does on every target.
    texels(1, 1) = -half;
    texels(1, 3) = cascade.tile[1] + half;
    cascade.caster = caster.cast<f32>();
    cascade.receiver = (texels * caster).cast<f32>();
}

} // namespace

Result<Unit, std::string> ShadowSettings::validate() const {
    if (cascades > max_shadow_cascades || (cascades != 0 && resolution == 0)) {
        return Err("shadow settings need at most " + std::to_string(max_shadow_cascades) +
                   " cascades and a non-zero resolution");
    }
    return Ok(unit);
}

ShadowAtlas ShadowAtlas::layout(const ShadowSettings &settings) {
    ShadowAtlas atlas;
    if (settings.cascades == 0) {
        // Surfaces still bind a shadow map; a frame without shadows never reads it.
        atlas.extent = {1, 1};
        return atlas;
    }
    const u32 columns = std::min(settings.cascades, 2U);
    const u32 rows = (settings.cascades + 1) / 2;
    atlas.extent = {columns * settings.resolution, rows * settings.resolution};
    for (u32 cascade = 0; cascade < settings.cascades; ++cascade) {
        atlas.tiles.push_back({(cascade % 2) * settings.resolution, (cascade / 2) * settings.resolution});
    }
    return atlas;
}

CullVolume CascadedShadows::casterVolume(const ShadowCascade &cascade, u8 classes) const {
    const std::array<Eigen::Vector3d, 6> normals{basis.right, -basis.right,       basis.up,
                                                 -basis.up,   basis.toward_light, -basis.toward_light};
    const std::array<f64, 6> offsets{cascade.radius, cascade.radius, cascade.radius,
                                     cascade.radius, cascade.radius, cascade.radius + caster_distance};
    CullVolume volume;
    volume.classes = classes;
    for (usize plane = 0; plane < normals.size(); ++plane) {
        // `normals` face into the box, each plane `offsets` from its center
        volume.frustum.planes[plane] =
            geometry::PlaneSurface3d(cascade.center - (normals[plane] * offsets[plane]), -normals[plane]);
    }
    return volume;
}

void CascadedShadows::includeCaster(usize index, const geometry::AxisAlignedBound3d &bounds) {
    const Eigen::Vector3d offset = bounds.center() - cascades[index].center;
    includeCasterReach(index, offset.dot(basis.toward_light) + basis.toward_light.cwiseAbs().dot(bounds.halfExtent()));
}

void CascadedShadows::includeCasterReach(usize index, f64 furthest) {
    ShadowCascade &cascade = cascades[index];
    const f64 near = std::min(furthest, cascade.radius + caster_distance);
    if (near > cascade.near) {
        cascade.near = near;
        project(basis, camera, cascade);
    }
}

Result<CascadedShadows, std::string> fitCascades(const FrameView &view, const Eigen::Vector3f &light_direction,
                                                 const ShadowSettings &settings, const FrameShadows &shadows) {
    auto valid = settings.validate();
    if (!valid) {
        return Err(std::move(valid).unwrap_err());
    }
    const auto non_negative = [](f32 value) { return value >= 0.0F && std::isfinite(value); };
    if (!non_negative(shadows.distance) || !non_negative(shadows.normal_offset) ||
        !non_negative(shadows.caster_distance) || !inUnitRange(shadows.split_lambda) || !inUnitRange(shadows.blend)) {
        return Err(std::string("frame shadows need a finite non-negative distance, normal offset and caster "
                               "distance, and a split lambda and blend in [0, 1]"));
    }
    const Eigen::Vector3d toward_light = light_direction.cast<f64>();
    if (!toward_light.allFinite() || toward_light.norm() < 1e-6) {
        return Err(std::string("shadow cascades need a light direction"));
    }
    const Eigen::Matrix3d view_to_world = view.view.topLeftCorner<3, 3>().cast<f64>().inverse();
    if (!view_to_world.allFinite()) {
        return Err(std::string("shadow cascades need an invertible view rotation"));
    }
    auto unprojected = unproject(view.projection);
    if (!unprojected) {
        return Err(std::move(unprojected).unwrap_err());
    }
    const Frustum &frustum = unprojected.unwrap();
    const Eigen::Vector3d &camera = view.position;
    CascadedShadows result;
    result.basis = basisToward(toward_light.normalized());
    result.camera = camera;
    result.caster_distance = shadows.caster_distance;
    result.view_forward = (view_to_world * frustum.forward).normalized().cast<f32>();
    const f64 near = frustum.near_depth;
    const f64 distance = std::min<f64>(shadows.distance, frustum.far_depth);
    if (settings.cascades == 0 || distance <= near) {
        return Ok(std::move(result));
    }
    const ShadowAtlas atlas = ShadowAtlas::layout(settings);
    const ShadowBasis &basis = result.basis;
    const f64 resolution = settings.resolution;
    f64 previous_split = 0.0;
    f64 begin = near;
    for (u32 index = 0; index < settings.cascades; ++index) {
        // Practical split scheme: logarithmic splits match perspective aliasing, uniform ones keep near cascades from
        // collapsing when the near plane is small.
        const f64 fraction = static_cast<f64>(index + 1) / settings.cascades;
        const f64 uniform = near + ((distance - near) * fraction);
        const f64 logarithmic = near > 0.0 ? near * std::pow(distance / near, fraction) : uniform;
        const f64 end = index + 1 == settings.cascades
                            ? distance
                            : (shadows.split_lambda * logarithmic) + ((1.0 - shadows.split_lambda) * uniform);
        const auto [center, radius] = boundingSphere(frustum, begin, end);

        ShadowCascade cascade;
        cascade.split = static_cast<f32>(end);
        cascade.radius = radius;
        const f64 texel = 2.0 * radius / resolution;
        cascade.texel_size = static_cast<f32>(texel);
        // Snapping the box to whole texels of a light-space grid fixed in the world keeps every caster on the same
        // texels while the camera moves.
        const Eigen::Vector3d world_center = camera + (view_to_world * center);
        const f64 snapped_right = std::floor(world_center.dot(basis.right) / texel) * texel;
        const f64 snapped_up = std::floor(world_center.dot(basis.up) / texel) * texel;
        const f64 depth = world_center.dot(basis.toward_light);
        cascade.center = (basis.right * snapped_right) + (basis.up * snapped_up) + (basis.toward_light * depth);
        cascade.near = radius;
        cascade.tile = atlas.tiles[index];
        cascade.resolution = settings.resolution;
        project(basis, camera, cascade);
        result.cascades.push_back(cascade);

        // Receivers in the blend band at this cascade's end also sample the next one, so it starts there.
        const f64 band = (end - previous_split) * shadows.blend;
        previous_split = end;
        begin = std::max(near, end - band);
    }
    return Ok(std::move(result));
}

} // namespace vernon::render

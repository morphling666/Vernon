"""Physically based atmosphere: Hillaire 2020, "A Scalable and Production
Ready Sky and Atmosphere Rendering Technique" (EGSR).

Lengths are kilometers and positions are relative to the planet center.
Every LUT is computed for a sun of unit illuminance; the sky pass scales by
the sun's illuminance. See specs/render/design.md, "Atmosphere".
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .common import PI, xyz
from .screen import ScreenRays, fullscreen_vertex, view_ray

TRANSMITTANCE_WIDTH = 256
TRANSMITTANCE_HEIGHT = 64
MULTI_SCATTERING_SIZE = 32
SKY_VIEW_WIDTH = 192
SKY_VIEW_HEIGHT = 108
AERIAL_PERSPECTIVE_SIZE = 32
# Slice k of the aerial perspective volume ends ((k + 0.5)^2 / size) * this
# many kilometers from the camera, so slices are densest near it.
AERIAL_PERSPECTIVE_KM_PER_SLICE = 4.0
AERIAL_PERSPECTIVE_SUBSTEPS = 4
# The compatibility tier's aerial perspective: the volume's slices as tiles
# of a 2D atlas, this many to a row, since fragments cannot draw a 3D texture.
AERIAL_ATLAS_COLUMNS = 8
AERIAL_ATLAS_WIDTH = AERIAL_PERSPECTIVE_SIZE * AERIAL_ATLAS_COLUMNS
AERIAL_ATLAS_HEIGHT = AERIAL_PERSPECTIVE_SIZE * (
    AERIAL_PERSPECTIVE_SIZE // AERIAL_ATLAS_COLUMNS
)
TRANSMITTANCE_STEPS = 40
MULTI_SCATTERING_STEPS = 40
MULTI_SCATTERING_SKY_ROWS = 8
MULTI_SCATTERING_GROUND_ROWS = 8
MULTI_SCATTERING_COLUMNS = 8
SKY_STEPS = 30
WORKGROUP = 8


@vd.struct(shared=True)
class AtmosphereMedium:
    # Scattering and absorption coefficients per kilometer (xyz).
    rayleigh_scattering: vd.Vector[vd.f32, 4]
    mie_scattering: vd.Vector[vd.f32, 4]
    mie_extinction: vd.Vector[vd.f32, 4]
    ozone_absorption: vd.Vector[vd.f32, 4]
    # Lambertian albedo of the planet's surface (xyz).
    ground_albedo: vd.Vector[vd.f32, 4]
    bottom_radius: vd.f32
    top_radius: vd.f32
    # Densities are exp(scale * height).
    rayleigh_density_scale: vd.f32
    mie_density_scale: vd.f32
    # Cornette-Shanks asymmetry.
    mie_phase_g: vd.f32
    # Ozone density is max(0, 1 - |height - center| / half_width).
    ozone_center: vd.f32
    ozone_half_width: vd.f32


@vd.struct(shared=True)
class AtmosphereView:
    # Camera position relative to the planet center (xyz).
    camera: vd.Vector[vd.f32, 4]
    # Unit direction toward the sun (xyz).
    sun_direction: vd.Vector[vd.f32, 4]
    # Sun illuminance outside the atmosphere (xyz).
    sun_illuminance: vd.Vector[vd.f32, 4]
    # Camera height above the planet surface, formed in f64 on the host: the
    # difference of two radii in f32 would lose meters.
    camera_height: vd.f32
    # cos of the sun disk's angular radius.
    sun_cos_radius: vd.f32


@vd.struct
class Medium:
    scattering: vd.Vector[vd.f32, 3]
    extinction: vd.Vector[vd.f32, 3]
    rayleigh: vd.Vector[vd.f32, 3]
    mie: vd.Vector[vd.f32, 3]


@vd.struct
class Scattered:
    # Luminance scattered toward the ray origin.
    luminance: vd.Vector[vd.f32, 3]
    # Transmittance from the origin to the end of the ray.
    transmittance: vd.Vector[vd.f32, 3]
    # In-scattered luminance for unit isotropic luminance at every point
    # (Hillaire's f_ms integrand).
    multi_scattering: vd.Vector[vd.f32, 3]


@vd.func
def sample_medium(medium: AtmosphereMedium, height: vd.f32) -> Medium:
    rayleigh_density = vd.exp(medium.rayleigh_density_scale * height)
    mie_density = vd.exp(medium.mie_density_scale * height)
    ozone_density = vd.max(
        1.0 - vd.abs(height - medium.ozone_center) / medium.ozone_half_width,
        0.0,
    )
    rayleigh = xyz(medium.rayleigh_scattering) * rayleigh_density
    mie = xyz(medium.mie_scattering) * mie_density
    extinction = (
        rayleigh
        + xyz(medium.mie_extinction) * mie_density
        + xyz(medium.ozone_absorption) * ozone_density
    )
    return Medium(rayleigh + mie, extinction, rayleigh, mie)


@vd.func
def rayleigh_phase(cos_theta: vd.f32) -> vd.f32:
    return 3.0 / (16.0 * PI) * (1.0 + cos_theta * cos_theta)


@vd.func
def mie_phase(g: vd.f32, cos_theta: vd.f32) -> vd.f32:
    k = 3.0 / (8.0 * PI) * (1.0 - g * g) / (2.0 + g * g)
    denominator = 1.0 + g * g - 2.0 * g * cos_theta
    return (
        k * (1.0 + cos_theta * cos_theta) / (denominator * vd.sqrt(denominator))
    )


@vd.func
def ground_distance(
    medium: AtmosphereMedium, height: vd.f32, mu: vd.f32
) -> vd.f32:
    # Distance from `height` along a ray at cos zenith `mu` to the planet,
    # or -1 when the ray misses it. r^2 - R^2 is formed as h (2R + h), which
    # keeps meters at planet radii in f32.
    r = medium.bottom_radius + height
    discriminant = r * r * mu * mu - height * (
        2.0 * medium.bottom_radius + height
    )
    distance = -1.0
    if mu < 0.0:
        if discriminant >= 0.0:
            distance = vd.max(-r * mu - vd.sqrt(discriminant), 0.0)
    return distance


@vd.func
def top_distance(
    medium: AtmosphereMedium, height: vd.f32, mu: vd.f32
) -> vd.f32:
    # Distance from inside the atmosphere to its top along cos zenith `mu`.
    r = medium.bottom_radius + height
    discriminant = (
        r * r * (mu * mu - 1.0) + medium.top_radius * medium.top_radius
    )
    return vd.max(-r * mu + vd.sqrt(vd.max(discriminant, 0.0)), 0.0)


@vd.func
def height_along(
    medium: AtmosphereMedium, height: vd.f32, mu: vd.f32, distance: vd.f32
) -> vd.f32:
    # Height after `distance` along the ray, from r_t^2 - R^2 = h (2R + h) +
    # t^2 + 2 r mu t without subtracting two radii.
    r = medium.bottom_radius + height
    squared = height * (2.0 * medium.bottom_radius + height) + distance * (
        distance + 2.0 * r * mu
    )
    radius = vd.sqrt(
        vd.max(squared + medium.bottom_radius * medium.bottom_radius, 0.0)
    )
    return squared / (radius + medium.bottom_radius)


@vd.func
def unit_to_texel(unit: vd.f32, size: vd.f32) -> vd.f32:
    # Maps [0, 1] onto the first through the last texel center.
    return 0.5 / size + unit * (1.0 - 1.0 / size)


@vd.func
def texel_to_unit(coordinate: vd.f32, size: vd.f32) -> vd.f32:
    return (coordinate - 0.5 / size) / (1.0 - 1.0 / size)


@vd.func
def horizon_length(medium: AtmosphereMedium) -> vd.f32:
    top = medium.top_radius
    bottom = medium.bottom_radius
    return vd.sqrt(top * top - bottom * bottom)


@vd.func
def horizon_distance(medium: AtmosphereMedium, height: vd.f32) -> vd.f32:
    # Distance from `height` to the planet's horizon, sqrt(r^2 - R^2), with
    # r^2 - R^2 formed as h (2R + h) as in ground_distance.
    return vd.sqrt(vd.max(height * (2.0 * medium.bottom_radius + height), 0.0))


@vd.func
def mean_transmittance(transmittance: vd.Vector[vd.f32, 3]) -> vd.f32:
    return (transmittance[0] + transmittance[1] + transmittance[2]) / 3.0


@vd.func
def transmittance_coordinates(
    medium: AtmosphereMedium, height: vd.f32, mu: vd.f32
) -> vd.Vector[vd.f32, 2]:
    # Bruneton and Neyret 2008, as in Hillaire's sample: x_r = rho / H and
    # x_mu places the distance to the top between its extremes, so rays
    # below the horizon are never stored.
    big_h = horizon_length(medium)
    rho = horizon_distance(medium, height)
    r = medium.bottom_radius + height
    distance = top_distance(medium, height, mu)
    d_min = medium.top_radius - r
    d_max = rho + big_h
    x_mu = (distance - d_min) / vd.max(d_max - d_min, 1e-6)
    x_r = rho / big_h
    return vd.Vector(
        [
            unit_to_texel(
                vd.clamp(x_mu, 0.0, 1.0), vd.f32(TRANSMITTANCE_WIDTH)
            ),
            unit_to_texel(
                vd.clamp(x_r, 0.0, 1.0), vd.f32(TRANSMITTANCE_HEIGHT)
            ),
        ]
    )


@vd.func
def transmittance_to_top(
    medium: AtmosphereMedium,
    lut: vd.Texture["2d", vd.f32],  # noqa: F722
    lut_sampler: vd.Sampler,
    height: vd.f32,
    mu: vd.f32,
) -> vd.Vector[vd.f32, 3]:
    coordinates = transmittance_coordinates(medium, height, mu)
    return xyz(vd.texture_sample(lut, lut_sampler, coordinates, 0.0))


@vd.func
def multi_scattering_coordinates(
    medium: AtmosphereMedium, height: vd.f32, sun_mu: vd.f32
) -> vd.Vector[vd.f32, 2]:
    size = vd.f32(MULTI_SCATTERING_SIZE)
    thickness = medium.top_radius - medium.bottom_radius
    return vd.Vector(
        [
            unit_to_texel(vd.clamp(sun_mu * 0.5 + 0.5, 0.0, 1.0), size),
            unit_to_texel(vd.clamp(height / thickness, 0.0, 1.0), size),
        ]
    )


@vd.func
def integrate(
    medium: AtmosphereMedium,
    transmittance: vd.Texture["2d", vd.f32],  # noqa: F722
    multi_scattering: vd.Texture["2d", vd.f32],  # noqa: F722
    lut_sampler: vd.Sampler,
    origin: vd.Vector[vd.f32, 3],
    origin_height: vd.f32,
    direction: vd.Vector[vd.f32, 3],
    sun: vd.Vector[vd.f32, 3],
    length: vd.f32,
    steps: vd.i32,
    step_exponent: vd.f32,
    isotropic: vd.u32,
    with_ground: vd.u32,
) -> Scattered:
    # Single scattering plus Hillaire's multiple-scattering term along
    # [0, length], with the energy-conserving integration of each step
    # (Hillaire 2015). Step k spans length * ((k, k + 1) / steps)^exponent:
    # 2 concentrates steps at the origin, where a camera inside the
    # atmosphere sits in its densest layers. `isotropic` replaces the phase
    # functions with 1 / 4pi and drops the multiple-scattering term, which is
    # how the multiple-scattering LUT integrates its second order.
    # `with_ground` adds the sunlit planet surface where the ray ends on it.
    r = vd.norm(origin)
    up = origin / r
    mu = vd.dot(up, direction)
    ground = ground_distance(medium, origin_height, mu)
    cos_theta = vd.dot(direction, sun)
    rayleigh_weight = rayleigh_phase(cos_theta)
    mie_weight = mie_phase(medium.mie_phase_g, cos_theta)
    luminance = vd.Vector([0.0, 0.0, 0.0])
    throughput = vd.Vector([1.0, 1.0, 1.0])
    multiple = vd.Vector([0.0, 0.0, 0.0])
    for index in range(steps):
        begin = length * vd.pow(vd.f32(index) / vd.f32(steps), step_exponent)
        end = length * vd.pow(vd.f32(index + 1) / vd.f32(steps), step_exponent)
        step = end - begin
        # The medium at each step's midpoint stands for the whole step.
        t = (begin + end) * 0.5
        height = height_along(medium, origin_height, mu, t)
        point = origin + direction * t
        point_up = vd.normalize(point)
        sun_mu = vd.dot(point_up, sun)
        sample = sample_medium(medium, height)
        extinction = vd.max(sample.extinction, vd.Vector([1e-9, 1e-9, 1e-9]))
        step_transmittance = vd.exp(extinction * (-step))
        to_sun = transmittance_to_top(
            medium, transmittance, lut_sampler, height, sun_mu
        )
        # The planet's shadow: a sun ray from the sample that hits the ground.
        lit = 1.0 if ground_distance(medium, height, sun_mu) < 0.0 else 0.0
        scattering = sample.scattering * (1.0 / (4.0 * PI))
        ambient = vd.Vector([0.0, 0.0, 0.0])
        if isotropic == vd.u32(0):
            scattering = (
                sample.rayleigh * rayleigh_weight + sample.mie * mie_weight
            )
            ambient = sample.scattering * xyz(
                vd.texture_sample(
                    multi_scattering,
                    lut_sampler,
                    multi_scattering_coordinates(medium, height, sun_mu),
                    0.0,
                )
            )
        source = to_sun * scattering * lit + ambient
        retained = vd.Vector([1.0, 1.0, 1.0]) - step_transmittance
        luminance = luminance + throughput * (source * retained / extinction)
        multiple = multiple + throughput * (
            sample.scattering * retained / extinction
        )
        throughput = throughput * step_transmittance
    if with_ground != vd.u32(0):
        if ground >= 0.0:
            if length >= ground * 0.999:
                surface = origin + direction * ground
                surface_up = vd.normalize(surface)
                sun_mu = vd.dot(surface_up, sun)
                to_sun = transmittance_to_top(
                    medium, transmittance, lut_sampler, 0.0, sun_mu
                )
                n_dot_l = vd.clamp(sun_mu, 0.0, 1.0)
                luminance = luminance + throughput * to_sun * xyz(
                    medium.ground_albedo
                ) * (n_dot_l / PI)
    return Scattered(luminance, throughput, multiple)


@vd.func
def ray_length(medium: AtmosphereMedium, height: vd.f32, mu: vd.f32) -> vd.f32:
    # Distance to the ground when the ray hits it, else to the top.
    ground = ground_distance(medium, height, mu)
    return ground if ground >= 0.0 else top_distance(medium, height, mu)


@vd.func
def top_entry(medium: AtmosphereMedium, height: vd.f32, mu: vd.f32) -> vd.f32:
    # From above the atmosphere: distance to where the ray enters it, or -1
    # when it misses. r^2 - top^2 is formed as (h - H)(2R + h + H) for the
    # thickness H.
    r = medium.bottom_radius + height
    thickness = medium.top_radius - medium.bottom_radius
    discriminant = r * r * mu * mu - (height - thickness) * (
        2.0 * medium.bottom_radius + height + thickness
    )
    entry = -1.0
    if mu < 0.0:
        if discriminant >= 0.0:
            entry = -r * mu - vd.sqrt(discriminant)
    return entry


@vd.func
def scatter_from_space(
    medium: AtmosphereMedium,
    transmittance: vd.Texture["2d", vd.f32],  # noqa: F722
    multi_scattering: vd.Texture["2d", vd.f32],  # noqa: F722
    lut_sampler: vd.Sampler,
    camera: vd.Vector[vd.f32, 3],
    height: vd.f32,
    direction: vd.Vector[vd.f32, 3],
    sun: vd.Vector[vd.f32, 3],
    limit: vd.f32,
    with_ground: vd.u32,
) -> Scattered:
    # A camera above the atmosphere has no LUT of its own view: march from
    # where the ray enters to where it lands, leaves, or reaches `limit`.
    mu = vd.dot(vd.normalize(camera), direction)
    entry = top_entry(medium, height, mu)
    result = Scattered(
        vd.Vector([0.0, 0.0, 0.0]),
        vd.Vector([1.0, 1.0, 1.0]),
        vd.Vector([0.0, 0.0, 0.0]),
    )
    if entry >= 0.0:
        if limit > entry:
            origin = camera + direction * entry
            thickness = medium.top_radius - medium.bottom_radius
            entry_mu = vd.dot(vd.normalize(origin), direction)
            length = vd.min(
                ray_length(medium, thickness, entry_mu), limit - entry
            )
            result = integrate(
                medium,
                transmittance,
                multi_scattering,
                lut_sampler,
                origin,
                thickness,
                direction,
                sun,
                length,
                SKY_STEPS,
                1.0,
                vd.u32(0),
                with_ground,
            )
    return result


@vd.fragment
def transmittance_fragment(
    medium: Annotated[AtmosphereMedium, vd.uniform()],
) -> vd.Vector[vd.f32, 4]:
    # Each LUT pass draws its whole LUT, so a fragment's coordinate is its
    # texel's center.
    texel = vd.fragment_coord()
    x_mu = texel_to_unit(
        texel[0] / vd.f32(TRANSMITTANCE_WIDTH), vd.f32(TRANSMITTANCE_WIDTH)
    )
    x_r = texel_to_unit(
        texel[1] / vd.f32(TRANSMITTANCE_HEIGHT), vd.f32(TRANSMITTANCE_HEIGHT)
    )
    big_h = horizon_length(medium)
    rho = big_h * x_r
    r = vd.sqrt(rho * rho + medium.bottom_radius * medium.bottom_radius)
    height = rho * rho / (r + medium.bottom_radius)
    d_min = medium.top_radius - r
    d_max = rho + big_h
    distance = d_min + x_mu * (d_max - d_min)
    mu = 1.0
    if distance > 0.0:
        mu = vd.clamp(
            (big_h * big_h - rho * rho - distance * distance)
            / (2.0 * r * distance),
            -1.0,
            1.0,
        )
    step = distance / vd.f32(TRANSMITTANCE_STEPS)
    depth = vd.Vector([0.0, 0.0, 0.0])
    for index in range(TRANSMITTANCE_STEPS):
        t = (vd.f32(index) + 0.5) * step
        depth = (
            depth
            + sample_medium(
                medium, height_along(medium, height, mu, t)
            ).extinction
            * step
        )
    return vd.Vector([vd.exp(depth * -1.0), 1.0])


@vd.fragment
def multi_scattering_fragment(
    medium: Annotated[AtmosphereMedium, vd.uniform()],
    transmittance: vd.Texture["2d", vd.f32],  # noqa: F722
    lut_sampler: vd.Sampler,
) -> vd.Vector[vd.f32, 4]:
    texel = vd.fragment_coord()
    size = vd.f32(MULTI_SCATTERING_SIZE)
    sun_mu = texel_to_unit(texel[0] / size, size) * 2.0 - 1.0
    height = texel_to_unit(texel[1] / size, size) * (
        medium.top_radius - medium.bottom_radius
    )
    r = medium.bottom_radius + height
    origin = vd.Vector([0.0, r, 0.0])
    sun = vd.Vector([vd.sqrt(vd.max(1.0 - sun_mu * sun_mu, 0.0)), sun_mu, 0.0])
    second_order = vd.Vector([0.0, 0.0, 0.0])
    transfer = vd.Vector([0.0, 0.0, 0.0])
    # Both integrals are means over the sphere because the isotropic phase is
    # 1 / 4pi. The integrand jumps where rays start to land, at the planet's
    # horizon below horizontal, so the zenith integral is split there; the
    # sky side clusters its rows toward the horizon, where grazing paths make
    # it steep.
    horizon = -horizon_distance(medium, height) / r
    sky_rows = MULTI_SCATTERING_SKY_ROWS
    ground_rows = MULTI_SCATTERING_GROUND_ROWS
    columns = MULTI_SCATTERING_COLUMNS
    for row in range(sky_rows + ground_rows):
        cos_phi = 0.0
        weight = 0.0
        if row < sky_rows:
            s = (vd.f32(row) + 0.5) / vd.f32(sky_rows)
            cos_phi = horizon + (1.0 - horizon) * s * s
            weight = 2.0 * s * (1.0 - horizon) / vd.f32(sky_rows)
        else:
            cos_phi = -1.0 + (horizon + 1.0) * (
                vd.f32(row - sky_rows) + 0.5
            ) / vd.f32(ground_rows)
            weight = (horizon + 1.0) / vd.f32(ground_rows)
        # Mean over azimuth, and halved: cos_phi spans an interval of 2.
        weight = weight * 0.5 / vd.f32(columns)
        sin_phi = vd.sqrt(vd.max(1.0 - cos_phi * cos_phi, 0.0))
        length = ray_length(medium, height, cos_phi)
        for column in range(columns):
            theta = 2.0 * PI * (vd.f32(column) + 0.5) / vd.f32(columns)
            direction = vd.Vector(
                [vd.cos(theta) * sin_phi, cos_phi, vd.sin(theta) * sin_phi]
            )
            result = integrate(
                medium,
                transmittance,
                transmittance,
                lut_sampler,
                origin,
                height,
                direction,
                sun,
                length,
                MULTI_SCATTERING_STEPS,
                1.0,
                vd.u32(1),
                vd.u32(1),
            )
            second_order = second_order + result.luminance * weight
            transfer = transfer + result.multi_scattering * weight
    # Every further order scales the previous one by f_ms: a geometric series.
    total = second_order / (vd.Vector([1.0, 1.0, 1.0]) - transfer)
    return vd.Vector([total, 1.0])


@vd.func
def lut_height(medium: AtmosphereMedium, height: vd.f32) -> vd.f32:
    # The LUTs of the view are for a camera inside the atmosphere; the sky
    # pass marches per pixel above it.
    return vd.clamp(height, 0.0, medium.top_radius - medium.bottom_radius)


@vd.func
def horizon_angles(
    medium: AtmosphereMedium, height: vd.f32
) -> vd.Vector[vd.f32, 2]:
    # (beta, zenith angle of the horizon): beta is the angle below the
    # horizontal plane at which the planet's limb lies.
    r = medium.bottom_radius + height
    cos_beta = horizon_distance(medium, height) / r
    beta = vd.acos(vd.clamp(cos_beta, -1.0, 1.0))
    return vd.Vector([beta, PI - beta])


@vd.func
def sky_view_coordinates(
    medium: AtmosphereMedium,
    height: vd.f32,
    view_mu: vd.f32,
    light_view_cos: vd.f32,
    hits_ground: vd.u32,
) -> vd.Vector[vd.f32, 2]:
    # Hillaire's non-linear latitude, densest at the horizon, which splits
    # the texture so that sky and ground never filter into each other.
    angles = horizon_angles(medium, height)
    beta = angles[0]
    horizon = angles[1]
    zenith = vd.acos(vd.clamp(view_mu, -1.0, 1.0))
    v = 0.0
    if hits_ground == vd.u32(0):
        coordinate = vd.clamp(zenith / horizon, 0.0, 1.0)
        v = (1.0 - vd.sqrt(1.0 - coordinate)) * 0.5
    else:
        coordinate = vd.clamp((zenith - horizon) / beta, 0.0, 1.0)
        v = vd.sqrt(coordinate) * 0.5 + 0.5
    u = vd.sqrt(vd.clamp(-light_view_cos * 0.5 + 0.5, 0.0, 1.0))
    return vd.Vector(
        [
            unit_to_texel(u, vd.f32(SKY_VIEW_WIDTH)),
            unit_to_texel(v, vd.f32(SKY_VIEW_HEIGHT)),
        ]
    )


@vd.func
def light_view_cos(
    up: vd.Vector[vd.f32, 3],
    direction: vd.Vector[vd.f32, 3],
    sun: vd.Vector[vd.f32, 3],
) -> vd.f32:
    # cos of the azimuth between the view and the sun around `up`; 1 when
    # either looks straight up or down and the azimuth is undefined.
    sun_horizontal = sun - up * vd.dot(up, sun)
    view_horizontal = direction - up * vd.dot(up, direction)
    lengths = vd.norm(sun_horizontal) * vd.norm(view_horizontal)
    return (
        vd.dot(sun_horizontal, view_horizontal) / lengths
        if lengths > 1e-6
        else 1.0
    )


@vd.func
def sky_view_luminance(
    medium: AtmosphereMedium,
    sky_view: vd.Texture["2d", vd.f32],  # noqa: F722
    lut_sampler: vd.Sampler,
    height: vd.f32,
    up: vd.Vector[vd.f32, 3],
    direction: vd.Vector[vd.f32, 3],
    sun: vd.Vector[vd.f32, 3],
) -> vd.Vector[vd.f32, 3]:
    mu = vd.dot(up, direction)
    lands = ground_distance(medium, height, mu) >= 0.0
    coordinates = sky_view_coordinates(
        medium,
        height,
        mu,
        light_view_cos(up, direction, sun),
        vd.u32(1) if lands else vd.u32(0),
    )
    return xyz(vd.texture_sample(sky_view, lut_sampler, coordinates, 0.0))


@vd.func
def sun_disk(view: AtmosphereView, direction: vd.Vector[vd.f32, 3]) -> vd.f32:
    # A uniform disk: luminance per unit illuminance over its solid angle.
    inside = vd.dot(direction, xyz(view.sun_direction)) >= view.sun_cos_radius
    return 1.0 / (2.0 * PI * (1.0 - view.sun_cos_radius)) if inside else 0.0


@vd.fragment
def sky_view_fragment(
    medium: Annotated[AtmosphereMedium, vd.uniform()],
    view: Annotated[AtmosphereView, vd.uniform()],
    transmittance: vd.Texture["2d", vd.f32],  # noqa: F722
    multi_scattering: vd.Texture["2d", vd.f32],  # noqa: F722
    lut_sampler: vd.Sampler,
) -> vd.Vector[vd.f32, 4]:
    texel = vd.fragment_coord()
    height = lut_height(medium, view.camera_height)
    u = texel_to_unit(texel[0] / vd.f32(SKY_VIEW_WIDTH), vd.f32(SKY_VIEW_WIDTH))
    v = texel_to_unit(
        texel[1] / vd.f32(SKY_VIEW_HEIGHT), vd.f32(SKY_VIEW_HEIGHT)
    )
    angles = horizon_angles(medium, height)
    beta = angles[0]
    horizon = angles[1]
    zenith = 0.0
    if v < 0.5:
        coordinate = 1.0 - 2.0 * v
        zenith = horizon * (1.0 - coordinate * coordinate)
    else:
        coordinate = v * 2.0 - 1.0
        zenith = horizon + beta * coordinate * coordinate
    view_mu = vd.cos(zenith)
    view_sin = vd.sqrt(vd.max(1.0 - view_mu * view_mu, 0.0))
    light_view_cos = -(u * u * 2.0 - 1.0)
    # A local frame with y up and the sun in the xy plane.
    camera_up = vd.normalize(xyz(view.camera))
    sun_mu = vd.dot(camera_up, xyz(view.sun_direction))
    sun = vd.Vector([vd.sqrt(vd.max(1.0 - sun_mu * sun_mu, 0.0)), sun_mu, 0.0])
    direction = vd.Vector(
        [
            view_sin * light_view_cos,
            view_mu,
            view_sin
            * vd.sqrt(vd.max(1.0 - light_view_cos * light_view_cos, 0.0)),
        ]
    )
    origin = vd.Vector([0.0, medium.bottom_radius + height, 0.0])
    result = integrate(
        medium,
        transmittance,
        multi_scattering,
        lut_sampler,
        origin,
        height,
        direction,
        sun,
        ray_length(medium, height, view_mu),
        SKY_STEPS,
        2.0,
        vd.u32(0),
        vd.u32(1),
    )
    return vd.Vector([result.luminance, 1.0])


@vd.func
def slice_distance(slice_index: vd.f32) -> vd.f32:
    size = vd.f32(AERIAL_PERSPECTIVE_SIZE)
    return (
        (slice_index + 0.5)
        * (slice_index + 0.5)
        / size
        * AERIAL_PERSPECTIVE_KM_PER_SLICE
    )


@vd.func
def distance_to_slice(distance: vd.f32) -> vd.f32:
    # Inverse of slice_distance in volume texture coordinates: slice k's end
    # lands on its texel center (k + 0.5) / size.
    size = vd.f32(AERIAL_PERSPECTIVE_SIZE)
    return vd.sqrt(
        vd.max(distance, 0.0) / (size * AERIAL_PERSPECTIVE_KM_PER_SLICE)
    )


@vd.func
def aerial_slice(distance: vd.f32) -> vd.f32:
    # The slice coordinate of `distance` kilometers: slice k ends at k + 0.5.
    return distance_to_slice(distance) * vd.f32(AERIAL_PERSPECTIVE_SIZE)


@vd.func
def faded_aerial(
    sample: vd.Vector[vd.f32, 4], slice_index: vd.f32
) -> vd.Vector[vd.f32, 4]:
    # Before the first slice's end, fade from no atmosphere at the camera
    # rather than extrapolate.
    weight = vd.clamp(slice_index * 2.0, 0.0, 1.0)
    return vd.Vector([xyz(sample) * weight, 1.0 - weight * (1.0 - sample[3])])


@vd.func
def aerial_perspective_at(
    volume: vd.Texture["3d", vd.f32],  # noqa: F722
    lut_sampler: vd.Sampler,
    ndc: vd.Vector[vd.f32, 2],
    distance: vd.f32,
) -> vd.Vector[vd.f32, 4]:
    # (in-scattered luminance, mean transmittance) from the camera to
    # `distance` kilometers along the pixel's ray.
    slice_index = aerial_slice(distance)
    coordinates = vd.Vector(
        [
            ndc * 0.5 + 0.5,
            vd.max(slice_index, 0.5) / vd.f32(AERIAL_PERSPECTIVE_SIZE),
        ]
    )
    sample = vd.texture_sample(volume, lut_sampler, coordinates, 0.0)
    return faded_aerial(sample, slice_index)


@vd.func
def aerial_atlas_tile(
    atlas: vd.Texture["2d", vd.f32],  # noqa: F722
    lut_sampler: vd.Sampler,
    uv: vd.Vector[vd.f32, 2],
    tile: vd.f32,
) -> vd.Vector[vd.f32, 4]:
    # Slice `tile` of the atlas at `uv` in [0, 1]^2, kept half a texel
    # inside the tile so the bilinear filter never reads its neighbors.
    size = vd.f32(AERIAL_PERSPECTIVE_SIZE)
    columns = vd.f32(AERIAL_ATLAS_COLUMNS)
    inset = vd.clamp(uv * size, 0.5, size - 0.5)
    row = vd.floor(tile / columns)
    column = tile - row * columns
    coordinates = vd.Vector(
        [
            (column * size + inset[0]) / vd.f32(AERIAL_ATLAS_WIDTH),
            (row * size + inset[1]) / vd.f32(AERIAL_ATLAS_HEIGHT),
        ]
    )
    return vd.texture_sample(atlas, lut_sampler, coordinates, 0.0)


@vd.func
def aerial_perspective_atlas_at(
    atlas: vd.Texture["2d", vd.f32],  # noqa: F722
    lut_sampler: vd.Sampler,
    ndc: vd.Vector[vd.f32, 2],
    distance: vd.f32,
) -> vd.Vector[vd.f32, 4]:
    # aerial_perspective_at over the atlas: the volume's linear filter across
    # slices, between the two slice centers around the distance.
    slice_index = aerial_slice(distance)
    last = vd.f32(AERIAL_PERSPECTIVE_SIZE - 1)
    depth = vd.clamp(slice_index - 0.5, 0.0, last)
    lower = vd.floor(depth)
    fraction = depth - lower
    uv = ndc * 0.5 + 0.5
    near = aerial_atlas_tile(atlas, lut_sampler, uv, lower)
    far = aerial_atlas_tile(atlas, lut_sampler, uv, vd.min(lower + 1.0, last))
    return faded_aerial(near + (far - near) * fraction, slice_index)


@vd.struct
class AerialColumn:
    # A froxel column's view ray from the camera at its LUT height: cos
    # zenith `mu`, and `end` kilometers to where it lands or leaves.
    origin: vd.Vector[vd.f32, 3]
    direction: vd.Vector[vd.f32, 3]
    height: vd.f32
    mu: vd.f32
    end: vd.f32


@vd.struct
class AerialSums:
    # Luminance in-scattered and transmittance from the camera to `begin`.
    luminance: vd.Vector[vd.f32, 3]
    throughput: vd.Vector[vd.f32, 3]
    begin: vd.f32


@vd.func
def aerial_column(
    medium: AtmosphereMedium,
    view: AtmosphereView,
    rays: ScreenRays,
    x: vd.f32,
    y: vd.f32,
) -> AerialColumn:
    size = vd.f32(AERIAL_PERSPECTIVE_SIZE)
    ndc = vd.Vector(
        [(x + 0.5) / size * 2.0 - 1.0, (y + 0.5) / size * 2.0 - 1.0]
    )
    direction = view_ray(rays, ndc)
    height = lut_height(medium, view.camera_height)
    origin = vd.normalize(xyz(view.camera)) * (medium.bottom_radius + height)
    mu = vd.dot(vd.normalize(origin), direction)
    return AerialColumn(
        origin, direction, height, mu, ray_length(medium, height, mu)
    )


@vd.func
def no_aerial_sums() -> AerialSums:
    return AerialSums(
        vd.Vector([0.0, 0.0, 0.0]), vd.Vector([1.0, 1.0, 1.0]), 0.0
    )


@vd.func
def march_slice(
    medium: AtmosphereMedium,
    transmittance: vd.Texture["2d", vd.f32],  # noqa: F722
    multi_scattering: vd.Texture["2d", vd.f32],  # noqa: F722
    lut_sampler: vd.Sampler,
    column: AerialColumn,
    sun: vd.Vector[vd.f32, 3],
    sums: AerialSums,
    slice_index: vd.f32,
) -> AerialSums:
    # Extends `sums` to the end of slice `slice_index`. Both tiers march a
    # column slice by slice like this, so their volumes agree.
    finish = vd.min(slice_distance(slice_index), column.end)
    result = sums
    if finish > sums.begin:
        segment = integrate(
            medium,
            transmittance,
            multi_scattering,
            lut_sampler,
            column.origin + column.direction * sums.begin,
            height_along(medium, column.height, column.mu, sums.begin),
            column.direction,
            sun,
            finish - sums.begin,
            AERIAL_PERSPECTIVE_SUBSTEPS,
            1.0,
            vd.u32(0),
            vd.u32(0),
        )
        result = AerialSums(
            sums.luminance + sums.throughput * segment.luminance,
            sums.throughput * segment.transmittance,
            finish,
        )
    return result


@vd.func
def aerial_texel(sums: AerialSums) -> vd.Vector[vd.f32, 4]:
    return vd.Vector([sums.luminance, mean_transmittance(sums.throughput)])


@vd.kernel(workgroup_size=(WORKGROUP, WORKGROUP, 1))
def aerial_perspective_kernel(
    medium: AtmosphereMedium,
    view: AtmosphereView,
    rays: ScreenRays,
    transmittance: vd.Texture["2d", vd.f32],  # noqa: F722
    multi_scattering: vd.Texture["2d", vd.f32],  # noqa: F722
    lut_sampler: vd.Sampler,
    volume: vd.Texture["3d", vd.rgba16_float, vd.write],  # noqa: F722
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    # One invocation per froxel column integrates outward and stores the
    # running sums at each slice's end: (in-scattered luminance, mean
    # transmittance).
    column = aerial_column(medium, view, rays, vd.f32(gid[0]), vd.f32(gid[1]))
    sun = xyz(view.sun_direction)
    sums = no_aerial_sums()
    for slice_index in range(AERIAL_PERSPECTIVE_SIZE):
        sums = march_slice(
            medium,
            transmittance,
            multi_scattering,
            lut_sampler,
            column,
            sun,
            sums,
            vd.f32(slice_index),
        )
        vd.texture_store(
            volume,
            vd.Vector([vd.i32(gid[0]), vd.i32(gid[1]), vd.i32(slice_index)]),
            aerial_texel(sums),
        )


@vd.fragment
def aerial_perspective_atlas_fragment(
    medium: Annotated[AtmosphereMedium, vd.uniform()],
    view: Annotated[AtmosphereView, vd.uniform()],
    rays: Annotated[ScreenRays, vd.uniform()],
    transmittance: vd.Texture["2d", vd.f32],  # noqa: F722
    multi_scattering: vd.Texture["2d", vd.f32],  # noqa: F722
    lut_sampler: vd.Sampler,
) -> vd.Vector[vd.f32, 4]:
    # The volume's texel for this atlas texel: each fragment marches its
    # column only through its own slice, which a fragment cannot share.
    texel = vd.fragment_coord()
    x = vd.u32(texel[0])
    y = vd.u32(texel[1])
    size = vd.u32(AERIAL_PERSPECTIVE_SIZE)
    last = (y // size) * vd.u32(AERIAL_ATLAS_COLUMNS) + x // size
    column = aerial_column(
        medium, view, rays, vd.f32(x % size), vd.f32(y % size)
    )
    sun = xyz(view.sun_direction)
    sums = no_aerial_sums()
    for slice_index in range(AERIAL_PERSPECTIVE_SIZE):
        if vd.u32(slice_index) <= last:
            sums = march_slice(
                medium,
                transmittance,
                multi_scattering,
                lut_sampler,
                column,
                sun,
                sums,
                vd.f32(slice_index),
            )
    return aerial_texel(sums)


class AerialPerspectiveVolume(vd.Module):
    def forward(
        self,
        medium: AtmosphereMedium,
        view: AtmosphereView,
        rays: ScreenRays,
        transmittance: vd.Texture["2d", vd.f32],  # noqa: F722
        multi_scattering: vd.Texture["2d", vd.f32],  # noqa: F722
        lut_sampler: vd.Sampler,
        volume: vd.Texture["3d", vd.rgba16_float, vd.write],  # noqa: F722
    ) -> None:
        groups = AERIAL_PERSPECTIVE_SIZE // WORKGROUP
        aerial_perspective_kernel(
            medium,
            view,
            rays,
            transmittance,
            multi_scattering,
            lut_sampler,
            volume,
            grid=(groups, groups, 1),
        )


LUT_TARGETS = vd.target_formats(colors={0: vd.rgba16_float})
# Each draws its whole LUT with one fullscreen triangle.
transmittance_lut = vd.pipeline(
    fullscreen_vertex, transmittance_fragment, targets=LUT_TARGETS
)
multi_scattering_lut = vd.pipeline(
    fullscreen_vertex, multi_scattering_fragment, targets=LUT_TARGETS
)
sky_view_lut = vd.pipeline(
    fullscreen_vertex, sky_view_fragment, targets=LUT_TARGETS
)

transmittance_asset = vd.program_asset(
    id="pipelines/sky/transmittance", program=transmittance_lut, variants=({},)
)
multi_scattering_asset = vd.program_asset(
    id="pipelines/sky/multi_scattering",
    program=multi_scattering_lut,
    variants=({},),
)
sky_view_asset = vd.program_asset(
    id="pipelines/sky/sky_view", program=sky_view_lut, variants=({},)
)
aerial_perspective_asset = vd.program_asset(
    id="pipelines/high/sky/aerial_perspective",
    program=AerialPerspectiveVolume(),
)
aerial_perspective_atlas_asset = vd.program_asset(
    id="pipelines/compatibility/sky/aerial_perspective",
    program=vd.pipeline(
        fullscreen_vertex,
        aerial_perspective_atlas_fragment,
        targets=LUT_TARGETS,
    ),
    variants=({},),
)

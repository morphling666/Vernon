"""The atmosphere LUT passes against float64 references of the same
integrals (Hillaire 2020): exact geometry, fine quadrature, and analytic
optical depths where they exist."""

import numpy as np
import pytest
import vernon_dsl as vd
from engine.render.shader import atmosphere as atm
from scipy.ndimage import map_coordinates

BOTTOM = 6360.0
TOP = 6460.0
RAYLEIGH = np.array([5.802e-3, 13.558e-3, 33.1e-3])
RAYLEIGH_HEIGHT = 8.0
MIE_SCATTERING = 3.996e-3
MIE_EXTINCTION = 4.40e-3
MIE_HEIGHT = 1.2
MIE_G = 0.8
OZONE = np.array([0.650e-3, 1.881e-3, 0.085e-3])
OZONE_CENTER = 25.0
OZONE_HALF_WIDTH = 15.0
ALBEDO = 0.3
CAMERA_HEIGHT = 0.5
SUN_MU = 0.5
LUT_USAGE = (
    "color_attachment",
    "sampled",
    "transfer_source",
    "transfer_destination",
)
VOLUME_USAGE = ("storage", "sampled", "transfer_source", "transfer_destination")


def _vector(values) -> np.ndarray:
    return np.array(
        [*np.broadcast_to(np.asarray(values, np.float64), (3,)), 0.0],
        np.float32,
    )


MEDIUM = {
    "rayleigh_scattering": _vector(RAYLEIGH),
    "mie_scattering": _vector(MIE_SCATTERING),
    "mie_extinction": _vector(MIE_EXTINCTION),
    "ozone_absorption": _vector(OZONE),
    "ground_albedo": _vector(ALBEDO),
    "bottom_radius": np.float32(BOTTOM),
    "top_radius": np.float32(TOP),
    "rayleigh_density_scale": np.float32(-1.0 / RAYLEIGH_HEIGHT),
    "mie_density_scale": np.float32(-1.0 / MIE_HEIGHT),
    "mie_phase_g": np.float32(MIE_G),
    "ozone_center": np.float32(OZONE_CENTER),
    "ozone_half_width": np.float32(OZONE_HALF_WIDTH),
}
SUN = np.array([np.sqrt(1.0 - SUN_MU * SUN_MU), SUN_MU, 0.0])
CAMERA = np.array([0.0, BOTTOM + CAMERA_HEIGHT, 0.0])
VIEW = {
    "camera": _vector(CAMERA),
    "sun_direction": _vector(SUN),
    "sun_illuminance": _vector(1.0),
    "camera_height": np.float32(CAMERA_HEIGHT),
    "sun_cos_radius": np.float32(np.cos(0.004756)),
}


def _perspective(fov_y: float, near: float, far: float) -> np.ndarray:
    focal = 1.0 / np.tan(fov_y / 2.0)
    return np.array(
        [
            [focal, 0.0, 0.0, 0.0],
            [0.0, focal, 0.0, 0.0],
            [
                0.0,
                0.0,
                (far + near) / (near - far),
                2.0 * far * near / (near - far),
            ],
            [0.0, 0.0, -1.0, 0.0],
        ]
    )


# An OpenGL camera looking along -z with the planet's up as +y; stored depth
# d maps to NDC z = 2d - 1.
DEPTH_TO_NDC = np.array(
    [[1.0, 0, 0, 0], [0, 1.0, 0, 0], [0, 0, 2.0, -1.0], [0, 0, 0, 1.0]]
)
SCREEN_TO_WORLD = (
    np.linalg.inv(_perspective(np.radians(60.0), 0.1, 1.0e5)) @ DEPTH_TO_NDC
)
RAYS = {"screen_to_world": SCREEN_TO_WORLD.astype(np.float32)}


def _densities(height):
    rayleigh = np.exp(-height / RAYLEIGH_HEIGHT)
    mie = np.exp(-height / MIE_HEIGHT)
    ozone = np.maximum(
        1.0 - np.abs(height - OZONE_CENTER) / OZONE_HALF_WIDTH, 0.0
    )
    return rayleigh, mie, ozone


def _extinction(height):
    rayleigh, mie, ozone = _densities(height)
    return (
        rayleigh[..., None] * RAYLEIGH
        + (mie * MIE_EXTINCTION)[..., None]
        + ozone[..., None] * OZONE
    )


def _height_along(height, mu, distance):
    r = BOTTOM + height
    return (
        np.sqrt(r * r + distance * distance + 2.0 * r * mu * distance) - BOTTOM
    )


def _top_distance(height, mu):
    r = BOTTOM + height
    return -r * mu + np.sqrt(
        np.maximum(r * r * (mu * mu - 1.0) + TOP * TOP, 0.0)
    )


def _ground_distance(height, mu):
    # NaN where the ray misses the planet.
    r = BOTTOM + height
    discriminant = r * r * (mu * mu - 1.0) + BOTTOM * BOTTOM
    hit = (mu < 0.0) & (discriminant >= 0.0)
    return np.where(
        hit, -r * mu - np.sqrt(np.maximum(discriminant, 0.0)), np.nan
    )


def _optical_depth(height, mu, length, steps=1000):
    fractions = (np.arange(steps) + 0.5) / steps
    extinction = _extinction(
        _height_along(
            height[..., None], mu[..., None], length[..., None] * fractions
        )
    )
    return extinction.sum(axis=-2) * (length / steps)[..., None]


def _to_sun(height, sun_mu, chunk=4096):
    # Transmittance to space, zero in the planet's shadow.
    flat_height = height.reshape(-1)
    flat_mu = sun_mu.reshape(-1)
    result = np.empty((flat_height.size, 3))
    for start in range(0, flat_height.size, chunk):
        part = slice(start, start + chunk)
        h, mu = flat_height[part], flat_mu[part]
        transmittance = np.exp(
            -_optical_depth(h, mu, _top_distance(h, mu), steps=200)
        )
        result[part] = np.where(
            np.isnan(_ground_distance(h, mu))[:, None], transmittance, 0.0
        )
    return result.reshape((*height.shape, 3))


def _rayleigh_phase(cos_theta):
    return 3.0 / (16.0 * np.pi) * (1.0 + cos_theta * cos_theta)


def _mie_phase(cos_theta):
    g = MIE_G
    k = 3.0 / (8.0 * np.pi) * (1.0 - g * g) / (2.0 + g * g)
    denominator = 1.0 + g * g - 2.0 * g * cos_theta
    return k * (1.0 + cos_theta * cos_theta) / denominator**1.5


def _march(
    origin,
    directions,
    sun,
    lengths,
    steps,
    multi_scattering=None,
    with_ground=True,
):
    """Luminance toward `origin` along each direction for unit sun
    illuminance, the transmittance over each length, and the f_ms transfer.

    Without `multi_scattering` the phase is isotropic, as in the multiple-
    scattering LUT's second order."""
    step = lengths / steps
    distances = (np.arange(steps) + 0.5)[None, :] * step[:, None]
    points = origin + directions[:, None, :] * distances[..., None]
    radius = np.linalg.norm(points, axis=-1)
    heights = radius - BOTTOM
    sun_mu = (points / radius[..., None]) @ sun
    rayleigh, mie, _ = _densities(heights)
    extinction = _extinction(heights)
    segment = extinction * step[:, None, None]
    throughput = np.exp(-(np.cumsum(segment, axis=1) - 0.5 * segment))
    to_sun = _to_sun(heights, sun_mu)
    rayleigh_scattering = rayleigh[..., None] * RAYLEIGH
    mie_scattering = (mie * MIE_SCATTERING)[..., None]
    scattering = rayleigh_scattering + mie_scattering
    if multi_scattering is None:
        source = to_sun * scattering / (4.0 * np.pi)
    else:
        cos_theta = (directions @ sun)[:, None, None]
        source = to_sun * (
            rayleigh_scattering * _rayleigh_phase(cos_theta)
            + mie_scattering * _mie_phase(cos_theta)
        )
        source = source + multi_scattering(heights, sun_mu) * scattering
    luminance = (throughput * source).sum(axis=1) * step[:, None]
    transfer = (throughput * scattering).sum(axis=1) * step[:, None]
    transmittance = np.exp(-segment.sum(axis=1))
    if with_ground:
        origin_up = origin / np.linalg.norm(origin)
        origin_height = np.linalg.norm(origin) - BOTTOM
        ground = _ground_distance(
            np.full(len(directions), origin_height), directions @ origin_up
        )
        lands = ~np.isnan(ground)
        if lands.any():
            surface = origin + directions[lands] * ground[lands, None]
            surface_mu = (
                surface / np.linalg.norm(surface, axis=-1, keepdims=True)
            ) @ sun
            lit = _to_sun(np.zeros(lands.sum()), surface_mu)
            luminance[lands] += (
                transmittance[lands]
                * lit
                * ALBEDO
                / np.pi
                * np.clip(surface_mu, 0.0, 1.0)[:, None]
            )
    return luminance, transmittance, transfer


def _ray_lengths(origin, directions):
    height = np.linalg.norm(origin) - BOTTOM
    mu = directions @ (origin / np.linalg.norm(origin))
    heights = np.full(len(directions), height)
    ground = _ground_distance(heights, mu)
    return np.where(np.isnan(ground), _top_distance(heights, mu), ground)


def _texel_unit(index, size):
    # The LUTs' texel-to-unit map: texel centers span [0, 1] end to end.
    return index / (size - 1.0)


def _lut_sampler(lut):
    """Bilinear clamp-to-edge sampling of a downloaded 2D LUT at texture
    coordinates, as the GPU's linear sampler does."""

    def sample(u, v):
        height, width = lut.shape[:2]
        coordinates = [np.ravel(v) * height - 0.5, np.ravel(u) * width - 0.5]
        channels = [
            map_coordinates(lut[..., c], coordinates, order=1, mode="nearest")
            for c in range(3)
        ]
        return np.stack(channels, axis=-1).reshape((*np.shape(u), 3))

    return sample


def _unit_to_texel(unit, size):
    return 0.5 / size + unit * (1.0 - 1.0 / size)


class _TransmittanceLut(vd.Module):
    def forward(
        self,
        medium: atm.AtmosphereMedium,
        render_pass: vd.RenderPass,
        draw: vd.DrawCommand,
    ) -> None:
        atm.transmittance_lut(medium=medium, render_pass=render_pass, draw=draw)


class _MultiScatteringLut(vd.Module):
    def forward(
        self,
        medium: atm.AtmosphereMedium,
        transmittance: vd.Texture["2d", vd.f32],  # noqa: F722
        lut_sampler: vd.Sampler,
        render_pass: vd.RenderPass,
        draw: vd.DrawCommand,
    ) -> None:
        atm.multi_scattering_lut(
            medium=medium,
            transmittance=transmittance,
            lut_sampler=lut_sampler,
            render_pass=render_pass,
            draw=draw,
        )


class _SkyViewLut(vd.Module):
    def forward(
        self,
        medium: atm.AtmosphereMedium,
        view: atm.AtmosphereView,
        transmittance: vd.Texture["2d", vd.f32],  # noqa: F722
        multi_scattering: vd.Texture["2d", vd.f32],  # noqa: F722
        lut_sampler: vd.Sampler,
        render_pass: vd.RenderPass,
        draw: vd.DrawCommand,
    ) -> None:
        atm.sky_view_lut(
            medium=medium,
            view=view,
            transmittance=transmittance,
            multi_scattering=multi_scattering,
            lut_sampler=lut_sampler,
            render_pass=render_pass,
            draw=draw,
        )


def _lut(height, width):
    return vd.Texture.zeros(
        shape=(height, width), format=vd.rgba16_float, usage=LUT_USAGE
    )


def _drawing(lut):
    # The fullscreen triangle covers the LUT; the target's extent is the
    # viewport.
    return (
        vd.render_pass(
            vd.RenderTarget.from_attachments(colors={0: lut}),
            color=vd.clear((0.0, 0.0, 0.0, 0.0)),
        ),
        vd.draw(vertex_count=3),
    )


# The LUTs are drawn on a Vulkan device, so the tests reading them carry the `gpu` marker.
@pytest.fixture(scope="module")
def luts():
    vd.init(arch=vd.vulkan)
    sampler = vd.sampler(address="clamp_to_edge")
    transmittance = _lut(atm.TRANSMITTANCE_HEIGHT, atm.TRANSMITTANCE_WIDTH)
    multi_scattering = _lut(
        atm.MULTI_SCATTERING_SIZE, atm.MULTI_SCATTERING_SIZE
    )
    sky_view = _lut(atm.SKY_VIEW_HEIGHT, atm.SKY_VIEW_WIDTH)
    size = atm.AERIAL_PERSPECTIVE_SIZE
    aerial = vd.Texture.zeros(
        shape=(size, size, size),
        format=vd.rgba16_float,
        dimension="3d",
        usage=VOLUME_USAGE,
    )
    _TransmittanceLut()(MEDIUM, *_drawing(transmittance))
    _MultiScatteringLut()(
        MEDIUM, transmittance, sampler, *_drawing(multi_scattering)
    )
    _SkyViewLut()(
        MEDIUM,
        VIEW,
        transmittance,
        multi_scattering,
        sampler,
        *_drawing(sky_view),
    )
    atm.AerialPerspectiveVolume()(
        MEDIUM, VIEW, RAYS, transmittance, multi_scattering, sampler, aerial
    )
    result = {
        "transmittance": transmittance.download().astype(np.float64),
        "multi_scattering": multi_scattering.download().astype(np.float64),
        "sky_view": sky_view.download().astype(np.float64),
        "aerial_perspective": aerial.download().astype(np.float64),
    }
    yield result
    vd.init(arch=vd.cpu)


def _multi_scattering_lookup(lut):
    sample = _lut_sampler(lut)
    size = atm.MULTI_SCATTERING_SIZE

    def lookup(height, sun_mu):
        u = _unit_to_texel(np.clip(sun_mu * 0.5 + 0.5, 0.0, 1.0), size)
        v = _unit_to_texel(np.clip(height / (TOP - BOTTOM), 0.0, 1.0), size)
        return sample(u, v)

    return lookup


def _transmittance_parameters():
    width, height = atm.TRANSMITTANCE_WIDTH, atm.TRANSMITTANCE_HEIGHT
    x_mu = _texel_unit(np.arange(width), width)[None, :]
    x_r = _texel_unit(np.arange(height), height)[:, None]
    horizon = np.sqrt(TOP * TOP - BOTTOM * BOTTOM)
    rho = horizon * x_r
    r = np.sqrt(rho * rho + BOTTOM * BOTTOM)
    d_min = TOP - r
    d_max = rho + horizon
    distance = d_min + x_mu * (d_max - d_min)
    with np.errstate(divide="ignore", invalid="ignore"):
        mu = np.where(
            distance > 0.0,
            np.clip(
                (horizon * horizon - rho * rho - distance * distance)
                / (2.0 * r * distance),
                -1.0,
                1.0,
            ),
            1.0,
        )
    return np.broadcast_to(r - BOTTOM, mu.shape), mu, distance


def _tent_integral(z):
    # Integral of the ozone tent from 0 to z.
    s = np.clip(
        (z - (OZONE_CENTER - OZONE_HALF_WIDTH)) / OZONE_HALF_WIDTH, 0.0, 2.0
    )
    return OZONE_HALF_WIDTH * np.where(
        s <= 1.0, 0.5 * s * s, 1.0 - 0.5 * (2.0 - s) ** 2
    )


@pytest.mark.gpu
def test_transmittance_zenith_matches_analytic_optical_depth(luts) -> None:
    height, mu, _ = _transmittance_parameters()
    np.testing.assert_allclose(mu[:, 0], 1.0, atol=1e-12)
    h = height[:, 0]
    thickness = TOP - BOTTOM
    depth = (
        RAYLEIGH
        * (
            RAYLEIGH_HEIGHT
            * (
                np.exp(-h / RAYLEIGH_HEIGHT)
                - np.exp(-thickness / RAYLEIGH_HEIGHT)
            )
        )[:, None]
        + (
            MIE_EXTINCTION
            * MIE_HEIGHT
            * (np.exp(-h / MIE_HEIGHT) - np.exp(-thickness / MIE_HEIGHT))
        )[:, None]
        + OZONE * (_tent_integral(thickness) - _tent_integral(h))[:, None]
    )
    np.testing.assert_allclose(
        luts["transmittance"][:, 0, :3], np.exp(-depth), atol=2e-3
    )


@pytest.mark.gpu
def test_transmittance_matches_quadrature_over_the_whole_lut(luts) -> None:
    height, mu, distance = _transmittance_parameters()
    reference = np.exp(-_optical_depth(height, mu, distance, steps=400))
    np.testing.assert_allclose(
        luts["transmittance"][..., :3], reference, atol=4e-3
    )


@pytest.mark.gpu
@pytest.mark.parametrize(
    "texel", [(31, 0), (16, 0), (24, 10), (20, 16), (31, 31), (12, 4)]
)
def test_multi_scattering_matches_a_finer_reference(luts, texel) -> None:
    size = atm.MULTI_SCATTERING_SIZE
    column, row = texel
    sun_mu = _texel_unit(column, size) * 2.0 - 1.0
    height = _texel_unit(row, size) * (TOP - BOTTOM)
    r = BOTTOM + height
    origin = np.array([0.0, r, 0.0])
    sun = np.array([np.sqrt(max(1.0 - sun_mu * sun_mu, 0.0)), sun_mu, 0.0])
    # A converged sphere quadrature, so the test also bounds the error of the
    # pass's 128 directions: Gauss-Legendre on each side of the horizon,
    # with the sky side's nodes squared toward it as the pass does.
    horizon = -np.sqrt(height * (2.0 * BOTTOM + height)) / r
    nodes, weights = np.polynomial.legendre.leggauss(32)
    nodes, weights = (nodes + 1.0) / 2.0, weights / 2.0
    cos_rows = np.concatenate(
        [horizon + (1.0 - horizon) * nodes**2, -1.0 + (horizon + 1.0) * nodes]
    )
    row_weights = np.concatenate(
        [weights * 2.0 * nodes * (1.0 - horizon), weights * (horizon + 1.0)]
    )
    columns = 16
    theta = 2.0 * np.pi * (np.arange(columns) + 0.5) / columns
    cos_phi, theta = np.meshgrid(cos_rows, theta, indexing="ij")
    sin_phi = np.sqrt(np.clip(1.0 - cos_phi * cos_phi, 0.0, 1.0))
    directions = np.stack(
        [np.cos(theta) * sin_phi, cos_phi, np.sin(theta) * sin_phi], axis=-1
    ).reshape(-1, 3)
    luminance, _, transfer = _march(
        origin, directions, sun, _ray_lengths(origin, directions), steps=60
    )
    # Sphere means: cos_phi spans 2 and azimuth is sampled uniformly.
    direction_weights = (np.repeat(row_weights, columns) / (2.0 * columns))[
        :, None
    ]
    second_order = (luminance * direction_weights).sum(axis=0)
    expected = second_order / (1.0 - (transfer * direction_weights).sum(axis=0))
    np.testing.assert_allclose(
        luts["multi_scattering"][row, column, :3],
        expected,
        rtol=0.02,
        atol=1e-5,
    )


@pytest.mark.gpu
def test_sky_view_matches_a_reference_march(luts) -> None:
    width, height = atm.SKY_VIEW_WIDTH, atm.SKY_VIEW_HEIGHT
    # Zenith, mid-sky, both sides of the horizon, and below it; toward the
    # sun, across, and away.
    rows = np.array([0, 27, 53, 54, 80, 107])
    columns = np.array([0, 96, 191])
    rows, columns = (
        grid.reshape(-1) for grid in np.meshgrid(rows, columns, indexing="ij")
    )
    u = _texel_unit(columns, width)
    v = _texel_unit(rows, height)
    r = BOTTOM + CAMERA_HEIGHT
    beta = np.arccos(
        np.sqrt(CAMERA_HEIGHT * (2.0 * BOTTOM + CAMERA_HEIGHT)) / r
    )
    horizon_zenith = np.pi - beta
    zenith = np.where(
        v < 0.5,
        horizon_zenith * (1.0 - (1.0 - 2.0 * v) ** 2),
        horizon_zenith + beta * (2.0 * v - 1.0) ** 2,
    )
    light_view_cos = 1.0 - 2.0 * u * u
    sin_zenith = np.sin(zenith)
    directions = np.stack(
        [
            sin_zenith * light_view_cos,
            np.cos(zenith),
            sin_zenith * np.sqrt(np.clip(1.0 - light_view_cos**2, 0.0, 1.0)),
        ],
        axis=-1,
    )
    lookup = _multi_scattering_lookup(luts["multi_scattering"])
    expected, _, _ = _march(
        CAMERA, directions, SUN, _ray_lengths(CAMERA, directions), 300, lookup
    )
    np.testing.assert_allclose(
        luts["sky_view"][rows, columns, :3], expected, rtol=0.02, atol=2e-5
    )


@pytest.mark.gpu
def test_aerial_perspective_matches_a_reference_march(luts) -> None:
    size = atm.AERIAL_PERSPECTIVE_SIZE
    # Center, the horizon's neighborhood, and corners that land on the
    # ground before the last slice.
    texels = np.array([(16, 16), (16, 20), (0, 0), (31, 31), (5, 27)])
    slices = np.array([0, 5, 15, 31])
    ndc = (texels + 0.5) / size * 2.0 - 1.0

    def point(depth):
        homogeneous = (
            np.c_[ndc, np.full(len(ndc), depth), np.ones(len(ndc))]
            @ SCREEN_TO_WORLD.T
        )
        return homogeneous[:, :3] / homogeneous[:, 3:]

    directions = point(1.0) - point(0.0)
    directions /= np.linalg.norm(directions, axis=-1, keepdims=True)
    ends = _ray_lengths(CAMERA, directions)
    lookup = _multi_scattering_lookup(luts["multi_scattering"])
    for slice_index in slices:
        distance = (
            (slice_index + 0.5) ** 2
            / size
            * atm.AERIAL_PERSPECTIVE_KM_PER_SLICE
        )
        lengths = np.minimum(distance, ends)
        luminance, transmittance, _ = _march(
            CAMERA, directions, SUN, lengths, 200, lookup, with_ground=False
        )
        stored = luts["aerial_perspective"][
            slice_index, texels[:, 1], texels[:, 0]
        ]
        np.testing.assert_allclose(
            stored[:, :3], luminance, rtol=0.02, atol=2e-5
        )
        np.testing.assert_allclose(
            stored[:, 3], transmittance.mean(axis=-1), atol=2e-3
        )

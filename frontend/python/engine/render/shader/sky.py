"""Sky passes: drawn after the opaque scene, before translucency.

A fullscreen triangle reads the scene's depth. Sky pixels replace the color
with the sky (alpha 0); scene pixels keep their color scaled by the alpha
the pass returns, plus the light it adds, so one blend state serves both.
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .atmosphere import (
    AtmosphereMedium,
    AtmosphereView,
    aerial_perspective_at,
    aerial_perspective_atlas_at,
    ground_distance,
    lut_height,
    mean_transmittance,
    scatter_from_space,
    sky_view_luminance,
    sun_disk,
    transmittance_to_top,
)
from .common import xyz
from .screen import ScreenRays, screen_point, screen_vertex, view_ray

# Effectively unbounded next to a planet, yet finite in f32 arithmetic.
UNBOUNDED_KM = 1.0e9


@vd.func
def scene_depth_at(
    scene_depth: vd.Texture["2d", vd.f32],  # noqa: F722
    coordinate: vd.Vector[vd.f32, 4],
) -> vd.f32:
    texel = vd.Vector([vd.i32(coordinate[0]), vd.i32(coordinate[1])])
    return vd.texture_load(scene_depth, texel)[0]


@vd.struct
class HeightFog:
    # xyz: unit world up.
    up: vd.Vector[vd.f32, 4]
    # Extinction per meter at the camera's height, formed on the host.
    camera_density: vd.f32
    falloff: vd.f32
    # The environment mip the fog's color is read from.
    lod: vd.f32


# The fog's color is the sky at least this far above the horizon, so the
# ground half of the cube never tints it.
FOG_MIN_ELEVATION = 0.05


@vd.func
def fog_transmittance(fog: HeightFog, offset: vd.Vector[vd.f32, 3]) -> vd.f32:
    # The exponential density integrated in closed form from the camera to
    # the camera-relative point offset.
    climb = fog.falloff * vd.dot(offset, xyz(fog.up))
    # Clamped so a ray straight down a deep valley cannot overflow.
    climb = vd.max(climb, -60.0)
    thinning = 1.0
    if vd.abs(climb) > 1.0e-4:
        thinning = (1.0 - vd.exp(-climb)) / climb
    return vd.exp(-fog.camera_density * vd.norm(offset) * thinning)


@vd.func
def fog_color_direction(
    fog: HeightFog, offset: vd.Vector[vd.f32, 3]
) -> vd.Vector[vd.f32, 3]:
    up = xyz(fog.up)
    direction = offset / vd.max(vd.norm(offset), 1.0e-6)
    return direction + up * vd.max(
        FOG_MIN_ELEVATION - vd.dot(direction, up), 0.0
    )


@vd.fragment
def cube_map_sky_fragment(
    ndc: Annotated[vd.Vector[vd.f32, 2], vd.varying()],
    rays: Annotated[ScreenRays, vd.uniform()],
    fog: Annotated[HeightFog, vd.uniform()],
    scene_depth: vd.Texture["2d", vd.f32],  # noqa: F722
    environment: vd.Texture["cube", vd.f32],  # noqa: F821
) -> vd.Vector[vd.f32, 4]:
    depth = scene_depth_at(scene_depth, vd.fragment_coord())
    color = vd.Vector([0.0, 0.0, 0.0, 1.0])
    if depth >= 1.0:
        color = vd.Vector(
            [xyz(vd.texture_sample(environment, view_ray(rays, ndc))), 0.0]
        )
    elif fog.camera_density > 0.0:
        # Premultiplied by the fog's opacity; alpha keeps the transmitted
        # scene.
        offset = screen_point(rays, ndc, depth)
        transmittance = fog_transmittance(fog, offset)
        haze = xyz(
            vd.texture_sample(
                environment, fog_color_direction(fog, offset), fog.lod
            )
        )
        color = vd.Vector([haze * (1.0 - transmittance), transmittance])
    return color


@vd.func
def scene_distance(
    rays: ScreenRays, ndc: vd.Vector[vd.f32, 2], depth: vd.f32
) -> vd.f32:
    # Kilometers from the camera to the scene pixel at stored depth `depth`.
    return vd.norm(screen_point(rays, ndc, depth)) * 0.001


@vd.func
def atmosphere_composite(
    ndc: vd.Vector[vd.f32, 2],
    medium: AtmosphereMedium,
    view: AtmosphereView,
    rays: ScreenRays,
    depth: vd.f32,
    transmittance: vd.Texture["2d", vd.f32],  # noqa: F722
    multi_scattering: vd.Texture["2d", vd.f32],  # noqa: F722
    sky_view: vd.Texture["2d", vd.f32],  # noqa: F722
    lut_sampler: vd.Sampler,
    aerial: vd.Vector[vd.f32, 4],
) -> vd.Vector[vd.f32, 4]:
    # `aerial` is the tier's aerial perspective at a scene pixel, read only
    # there and only from inside the atmosphere.
    direction = view_ray(rays, ndc)
    camera = xyz(view.camera)
    sun = xyz(view.sun_direction)
    up = vd.normalize(camera)
    mu = vd.dot(up, direction)
    # Inside, the view's LUTs hold the answer; above, every pixel marches.
    inside = view.camera_height < medium.top_radius - medium.bottom_radius
    height = lut_height(medium, view.camera_height)
    luminance = vd.Vector([0.0, 0.0, 0.0])
    alpha = 1.0
    if depth >= 1.0:
        alpha = 0.0
        # Transmittance to space along the view, zero where it lands.
        to_space = vd.Vector([0.0, 0.0, 0.0])
        if inside:
            luminance = sky_view_luminance(
                medium, sky_view, lut_sampler, height, up, direction, sun
            )
            if ground_distance(medium, height, mu) < 0.0:
                to_space = transmittance_to_top(
                    medium, transmittance, lut_sampler, height, mu
                )
        else:
            result = scatter_from_space(
                medium,
                transmittance,
                multi_scattering,
                lut_sampler,
                camera,
                view.camera_height,
                direction,
                sun,
                UNBOUNDED_KM,
                vd.u32(1),
            )
            luminance = result.luminance
            if ground_distance(medium, view.camera_height, mu) < 0.0:
                to_space = result.transmittance
        luminance = luminance + to_space * sun_disk(view, direction)
    else:
        if inside:
            luminance = xyz(aerial)
            alpha = aerial[3]
        else:
            result = scatter_from_space(
                medium,
                transmittance,
                multi_scattering,
                lut_sampler,
                camera,
                view.camera_height,
                direction,
                sun,
                scene_distance(rays, ndc, depth),
                vd.u32(0),
            )
            luminance = result.luminance
            alpha = mean_transmittance(result.transmittance)
    return vd.Vector([luminance * xyz(view.sun_illuminance), alpha])


@vd.fragment
def atmosphere_sky_fragment(
    ndc: Annotated[vd.Vector[vd.f32, 2], vd.varying()],
    medium: Annotated[AtmosphereMedium, vd.uniform()],
    view: Annotated[AtmosphereView, vd.uniform()],
    rays: Annotated[ScreenRays, vd.uniform()],
    scene_depth: vd.Texture["2d", vd.f32],  # noqa: F722
    transmittance: vd.Texture["2d", vd.f32],  # noqa: F722
    multi_scattering: vd.Texture["2d", vd.f32],  # noqa: F722
    sky_view: vd.Texture["2d", vd.f32],  # noqa: F722
    aerial_perspective: vd.Texture["3d", vd.f32],  # noqa: F722
    lut_sampler: vd.Sampler,
) -> vd.Vector[vd.f32, 4]:
    depth = scene_depth_at(scene_depth, vd.fragment_coord())
    aerial = vd.Vector([0.0, 0.0, 0.0, 1.0])
    if depth < 1.0:
        aerial = aerial_perspective_at(
            aerial_perspective,
            lut_sampler,
            ndc,
            scene_distance(rays, ndc, depth),
        )
    return atmosphere_composite(
        ndc,
        medium,
        view,
        rays,
        depth,
        transmittance,
        multi_scattering,
        sky_view,
        lut_sampler,
        aerial,
    )


@vd.fragment
def atmosphere_atlas_sky_fragment(
    ndc: Annotated[vd.Vector[vd.f32, 2], vd.varying()],
    medium: Annotated[AtmosphereMedium, vd.uniform()],
    view: Annotated[AtmosphereView, vd.uniform()],
    rays: Annotated[ScreenRays, vd.uniform()],
    scene_depth: vd.Texture["2d", vd.f32],  # noqa: F722
    transmittance: vd.Texture["2d", vd.f32],  # noqa: F722
    multi_scattering: vd.Texture["2d", vd.f32],  # noqa: F722
    sky_view: vd.Texture["2d", vd.f32],  # noqa: F722
    aerial_perspective: vd.Texture["2d", vd.f32],  # noqa: F722
    lut_sampler: vd.Sampler,
) -> vd.Vector[vd.f32, 4]:
    depth = scene_depth_at(scene_depth, vd.fragment_coord())
    aerial = vd.Vector([0.0, 0.0, 0.0, 1.0])
    if depth < 1.0:
        aerial = aerial_perspective_atlas_at(
            aerial_perspective,
            lut_sampler,
            ndc,
            scene_distance(rays, ndc, depth),
        )
    return atmosphere_composite(
        ndc,
        medium,
        view,
        rays,
        depth,
        transmittance,
        multi_scattering,
        sky_view,
        lut_sampler,
        aerial,
    )


SKY_STATE = vd.graphics_state(
    color_blends={
        0: vd.ColorBlendState(
            enabled=True,
            source_color=vd.BlendFactor.ONE,
            destination_color=vd.BlendFactor.SOURCE_ALPHA,
            source_alpha=vd.BlendFactor.ZERO,
            destination_alpha=vd.BlendFactor.ONE,
        ),
    },
)
SKY_TARGETS = vd.target_formats(colors={0: vd.rgba16_float})

cube_map_sky_asset = vd.program_asset(
    id="pipelines/sky/cube_map",
    program=vd.pipeline(
        screen_vertex,
        cube_map_sky_fragment,
        state=SKY_STATE,
        targets=SKY_TARGETS,
    ),
    variants=({},),
)
atmosphere_sky_asset = vd.program_asset(
    id="pipelines/high/sky/atmosphere",
    program=vd.pipeline(
        screen_vertex,
        atmosphere_sky_fragment,
        state=SKY_STATE,
        targets=SKY_TARGETS,
    ),
    variants=({},),
)
atmosphere_atlas_sky_asset = vd.program_asset(
    id="pipelines/compatibility/sky/atmosphere",
    program=vd.pipeline(
        screen_vertex,
        atmosphere_atlas_sky_fragment,
        state=SKY_STATE,
        targets=SKY_TARGETS,
    ),
    variants=({},),
)

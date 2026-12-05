"""Image-based lighting from the sky's cube map.

The diffuse part is the sky's irradiance as order-2 spherical harmonics
(Ramamoorthi and Hanrahan, "An Efficient Representation for Irradiance
Environment Maps", 2001), projected every frame on the GPU into a 9x1
texture, one coefficient per texel. The specular part samples the sky's mip
chain by roughness and weights it with Karis' analytic environment BRDF
("Physically Based Shading on Mobile", 2014), so no LUT is bound.
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .common import PI, xyz
from .screen import fullscreen_vertex

SH_COEFFICIENTS = 9
# Samples per face edge of the projection; the projection reads the mip about
# this wide, so every sample covers about one texel.
FACE_SAMPLES = 16
# exp2(-9.28 x) as exp(-9.28 ln(2) x).
_EXP2_SCALE = -9.28 * 0.6931471805599453


@vd.func
def sh_basis(index: vd.i32, d: vd.Vector[vd.f32, 3]) -> vd.f32:
    # The real orthonormal basis in the order (l, m) = (0, 0), (1, -1),
    # (1, 0), (1, 1), (2, -2), (2, -1), (2, 0), (2, 1), (2, 2).
    x = d[0]
    y = d[1]
    z = d[2]
    value = 0.282095
    if index == vd.i32(1):
        value = 0.488603 * y
    if index == vd.i32(2):
        value = 0.488603 * z
    if index == vd.i32(3):
        value = 0.488603 * x
    if index == vd.i32(4):
        value = 1.092548 * x * y
    if index == vd.i32(5):
        value = 1.092548 * y * z
    if index == vd.i32(6):
        value = 0.315392 * (3.0 * z * z - 1.0)
    if index == vd.i32(7):
        value = 1.092548 * x * z
    if index == vd.i32(8):
        value = 0.546274 * (x * x - y * y)
    return value


@vd.func
def cube_face_direction(
    face: vd.i32, s: vd.f32, t: vd.f32
) -> vd.Vector[vd.f32, 3]:
    # The cube map convention's face table: (s, t) in [-1, 1] grow with the
    # face's columns and rows, and faces run +x, -x, +y, -y, +z, -z.
    direction = vd.Vector([1.0, t * -1.0, s * -1.0])
    if face == vd.i32(1):
        direction = vd.Vector([-1.0, t * -1.0, s])
    if face == vd.i32(2):
        direction = vd.Vector([s, 1.0, t])
    if face == vd.i32(3):
        direction = vd.Vector([s, -1.0, t * -1.0])
    if face == vd.i32(4):
        direction = vd.Vector([s, t * -1.0, 1.0])
    if face == vd.i32(5):
        direction = vd.Vector([s * -1.0, t * -1.0, -1.0])
    return direction


@vd.struct(shared=True)
class SkyLightConstants:
    # The environment's mip level the projection samples.
    lod: vd.f32
    # Scales the sky's radiance as surfaces receive it.
    intensity: vd.f32


@vd.fragment
def irradiance_fragment(
    constants: Annotated[SkyLightConstants, vd.uniform()],
    environment: vd.Texture["cube", vd.f32],  # noqa: F821
) -> vd.Vector[vd.f32, 4]:
    index = vd.i32(vd.fragment_coord()[0])
    step = 2.0 / vd.f32(FACE_SAMPLES)
    total = vd.Vector([0.0, 0.0, 0.0])
    for face in range(6):
        for row in range(FACE_SAMPLES):
            t = (vd.f32(row) + 0.5) * step - 1.0
            for column in range(FACE_SAMPLES):
                s = (vd.f32(column) + 0.5) * step - 1.0
                # A texel's solid angle is step^2 / (1 + s^2 + t^2)^(3/2).
                along = 1.0 + s * s + t * t
                weight = step * step / (along * vd.sqrt(along))
                d = vd.normalize(cube_face_direction(vd.i32(face), s, t))
                radiance = xyz(vd.texture_sample(environment, d, constants.lod))
                total = total + radiance * (sh_basis(index, d) * weight)
    # The clamped cosine's band factors turn radiance into irradiance.
    band = PI
    if index > vd.i32(0):
        band = 2.0 * PI / 3.0
    if index > vd.i32(3):
        band = PI / 4.0
    return vd.Vector([total * (band * constants.intensity), 1.0])


@vd.func
def sky_irradiance(
    coefficients: vd.Texture["2d", vd.f32],  # noqa: F722
    normal: vd.Vector[vd.f32, 3],
) -> vd.Vector[vd.f32, 3]:
    total = vd.Vector([0.0, 0.0, 0.0])
    for index in range(SH_COEFFICIENTS):
        texel = vd.texture_load(
            coefficients, vd.Vector([vd.i32(index), vd.i32(0)])
        )
        total = total + xyz(texel) * sh_basis(vd.i32(index), normal)
    return vd.max(total, vd.Vector([0.0, 0.0, 0.0]))


@vd.func
def environment_brdf(
    f0: vd.Vector[vd.f32, 3], roughness: vd.f32, n_dot_v: vd.f32
) -> vd.Vector[vd.f32, 3]:
    # Karis' fit of the split-sum BRDF integral: f0 * scale + bias.
    r = vd.Vector([-1.0, -0.0275, -0.572, 0.022]) * roughness + vd.Vector(
        [1.0, 0.0425, 1.04, -0.04]
    )
    a004 = vd.min(r[0] * r[0], vd.exp(_EXP2_SCALE * n_dot_v)) * r[0] + r[1]
    scale = -1.04 * a004 + r[2]
    bias = 1.04 * a004 + r[3]
    return f0 * scale + vd.Vector([bias, bias, bias])


@vd.func
def sky_reflection(
    environment: vd.Texture["cube", vd.f32],  # noqa: F821
    sampler: vd.Sampler,
    settings: vd.Vector[vd.f32, 4],
    reflected: vd.Vector[vd.f32, 3],
    roughness: vd.f32,
) -> vd.Vector[vd.f32, 3]:
    # The sky's box-filtered mips stand in for its GGX prefiltering: a
    # rougher surface reads a blurrier level. settings.x is the last level,
    # settings.y the reflection's intensity.
    lod = roughness * settings[0]
    texel = vd.texture_sample(environment, sampler, reflected, lod)
    return xyz(texel) * settings[1]


IRRADIANCE_TARGETS = vd.target_formats(colors={0: vd.rgba16_float})

irradiance_asset = vd.program_asset(
    id="pipelines/sky/irradiance",
    program=vd.pipeline(
        fullscreen_vertex,
        irradiance_fragment,
        targets=IRRADIANCE_TARGETS,
    ),
    variants=({},),
)

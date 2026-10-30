"""Shading models: surface output Structs whose `shade()` contexts call."""

from __future__ import annotations

import vernon_dsl as vd

from .common import PI, xyz
from .sky_light import environment_brdf, sky_irradiance, sky_reflection
from .surface import Lighting

INV_PI = 1.0 / PI
DIELECTRIC_F0 = 0.04


@vd.struct
class DefaultLit:
    base_color: vd.Vector[vd.f32, 3]
    metallic: vd.f32
    roughness: vd.f32
    normal: vd.Vector[vd.f32, 3]
    # Fraction of the ambient light that reaches the surface; direct light is
    # occluded by the shadow map instead.
    occlusion: vd.f32
    emissive: vd.Vector[vd.f32, 3]
    opacity: vd.f32

    @vd.func
    def shade(
        self,
        lighting: Lighting,
        view_direction: vd.Vector[vd.f32, 3],
        irradiance: vd.Texture["2d", vd.f32],  # noqa: F722
        environment: vd.Texture["cube", vd.f32],  # noqa: F821
        environment_sampler: vd.Sampler,
    ) -> vd.Vector[vd.f32, 4]:
        n = self.normal
        v = view_direction
        light = xyz(lighting.direction)
        h = vd.normalize(light + v)
        n_dot_l = vd.max(vd.dot(n, light), 0.0)
        n_dot_v = vd.max(vd.dot(n, v), 1e-4)
        n_dot_h = vd.max(vd.dot(n, h), 0.0)
        v_dot_h = vd.max(vd.dot(v, h), 0.0)

        alpha = vd.max(self.roughness * self.roughness, 1e-3)
        alpha2 = alpha * alpha
        d_denominator = n_dot_h * n_dot_h * (alpha2 - 1.0) + 1.0
        distribution = alpha2 * INV_PI / (d_denominator * d_denominator)

        k = (self.roughness + 1.0) * (self.roughness + 1.0) * 0.125
        visibility = 1.0 / (
            (n_dot_l * (1.0 - k) + k) * (n_dot_v * (1.0 - k) + k) * 4.0
        )

        f0 = self.base_color * self.metallic + vd.Vector(
            [DIELECTRIC_F0, DIELECTRIC_F0, DIELECTRIC_F0]
        ) * (1.0 - self.metallic)
        fresnel_weight = vd.pow(1.0 - v_dot_h, 5.0)
        fresnel = f0 + (vd.Vector([1.0, 1.0, 1.0]) - f0) * fresnel_weight

        specular = fresnel * (distribution * visibility)
        diffuse = (
            (vd.Vector([1.0, 1.0, 1.0]) - fresnel)
            * (1.0 - self.metallic)
            * self.base_color
            * INV_PI
        )
        direct = (diffuse + specular) * xyz(lighting.radiance) * n_dot_l
        diffuse_color = self.base_color * (1.0 - self.metallic)
        sky_diffuse = sky_irradiance(irradiance, n) * diffuse_color * INV_PI
        reflected = n * (2.0 * vd.dot(n, v)) - v
        sky_specular = sky_reflection(
            environment,
            environment_sampler,
            lighting.environment,
            reflected,
            self.roughness,
        ) * environment_brdf(f0, self.roughness, n_dot_v)
        ambient = (
            xyz(lighting.ambient) * self.base_color + sky_diffuse + sky_specular
        ) * self.occlusion
        return vd.Vector([direct + ambient + self.emissive, self.opacity])


@vd.struct
class Unlit:
    color: vd.Vector[vd.f32, 3]
    opacity: vd.f32

    @vd.func
    def shade(
        self,
        lighting: Lighting,
        view_direction: vd.Vector[vd.f32, 3],
        irradiance: vd.Texture["2d", vd.f32],  # noqa: F722
        environment: vd.Texture["cube", vd.f32],  # noqa: F821
        environment_sampler: vd.Sampler,
    ) -> vd.Vector[vd.f32, 4]:
        return vd.Vector([self.color, self.opacity])

from abc import abstractmethod
from enum import Enum
import engine.types as vn

EPS = 1e-6
PI2 = vn.pi * vn.pi
INV_PI = 1.0 / vn.pi
LIGHT_WIDTH = 0.04
NUM_RINGS = 10

POINT_LIGHT = 0
DIRECTIONAL_LIGHT = 1
SPOT_LIGHT = 2


class LightKind(Enum):
    PointLightKind = 0
    DirectionalLightKind = 1
    SpotLightKind = 2


class Light:

    def __init__(self, kind):
        self.kind: LightKind = kind

    # direction from pos to light
    @abstractmethod
    def get_light_direction(self, pos: vn.vec3):
        pass


class DirectionalLight(Light):

    def __init__(self, direction: vn.vec3, radiance: vn.vec3):
        super().__init__(LightKind.DirectionalLightKind)
        self.direction = direction
        self.radiance = radiance

    def get_light_direction(self, pos: vn.vec3):
        return -self.direction

    def calc_radiance(self, pos: vn.vec3):
        return self.radiance


class PointLight(Light):

    def __init__(self, position: vn.vec3, intensity: vn.vec3, constant: float,
                 linear: float, quadratic: float):
        super().__init__(LightKind.PointLightKind)
        self.position = position
        self.intensity = intensity
        self.constant = constant
        self.linear = linear
        self.quadratic = quadratic

    def get_light_direction(self, pos: vn.vec3):
        return self.position - pos

    def calc_radiance(self, pos: vn.vec3):
        light_dir = self.position - pos
        r_square = vn.dot(light_dir, light_dir)
        # attenuation
        distance = vn.length(light_dir)
        radiance = self.intensity / (self.constant + self.linear * distance +
                                     self.quadratic * r_square)
        return radiance


class SpotLight(PointLight):

    def __init__(self, position: vn.vec3, intensity: vn.vec3,
                 direction: vn.vec3, cutoff: float, outer_cutoff: float,
                 constant: float, linear: float, quadratic: float):
        super().__init__(position, intensity, constant, linear, quadratic)
        self.direction = direction
        self.cutoff = cutoff
        self.outer_cutoff = outer_cutoff

    def calc_radiance(self, pos: vn.vec3):
        # spotlight (soft edges)
        light_dir = self.position - pos
        light_dir_norm = vn.normalize(light_dir)
        theta = vn.dot(light_dir_norm, vn.normalize(-self.direction))
        r_square = vn.dot(light_dir, light_dir)
        epsilon = (self.cutoff - self.outer_cutoff)
        factor = vn.clamp((theta - self.outer_cutoff) / epsilon, 0.0, 1.0)
        distance = vn.length(light_dir)
        radiance = (factor * self.intensity) / (
            self.constant + self.linear * distance + self.quadratic * r_square)

        return radiance


# class Light:
#     # point light and spot light
#     position: vec3
#     # diretional light and spot light
#     direction: vec3
#     # point light and spot light
#     intensity: vec3
#     # diretional light
#     radiance: vec3
#     # spot light
#     cutoff: float
#     # spot light
#     outer_cutoff: float
#     # attenuation param
#     # point light and spot light
#     constant: float
#     linear: float
#     quadratic: float
#     light_type: int


def rand_1to1(x: float) -> float:
    # -1 -1
    return vn.fract(vn.sin(x) * 10000.0)


def rand_2to1(uv: vn.vec2) -> float:
    # 0 - 1
    a: float = 12.9898
    b: float = 78.233
    c: float = 43758.5453
    dt: float = vn.dot(uv, vn.vec2(a, b))
    sn: float = vn.mod(dt, vn.pi)
    return vn.fract(vn.sin(sn) * c)


def unpack(rgba_depth: vn.vec4) -> float:
    bit_shift = vn.vec4(1.0, 1.0 / 256.0, 1.0 / (256.0 * 256.0),
                        1.0 / (256.0 * 256.0 * 256.0))
    return vn.dot(rgba_depth, bit_shift)


# vn.vec2 poissonDisk[NUM_SAMPLES];


# NUM_RINGS NUM_SAMPLES
def poisson_disk_samples(random_seed: vn.vec2, rings_num: int, sample_num: int):
    poisson_disk = [vn.vec2(0, 0)] * sample_num
    angle_step = PI2 * float(rings_num) / float(sample_num)
    inv_num_samples = 1.0 / float(sample_num)
    angle = rand_2to1(random_seed) * PI2
    radius = inv_num_samples
    radius_step = radius

    for i in range(sample_num):
        poisson_disk[i] = vn.vec2(vn.cos(angle), vn.sin(angle)) * vn.pow(
            radius, 0.75)
        radius += radius_step
        angle += angle_step

    return poisson_disk


def uniform_disk_samples(random_seed: vn.vec2, sample_num: int):
    uniform_disk = [vn.vec2(0, 0)] * sample_num

    rand_num = rand_2to1(random_seed)
    sample_x = rand_1to1(rand_num)
    sample_y = rand_1to1(sample_x)

    angle = sample_x * PI2
    radius = vn.sqrt(sample_y)

    for i in range(sample_num):
        uniform_disk[i] = vn.vec2(radius * vn.cos(angle),
                                  radius * vn.sin(angle))

        sample_x = rand_1to1(sample_y)
        sample_y = rand_1to1(sample_x)

        angle = sample_x * PI2
        radius = vn.sqrt(sample_y)

    return uniform_disk


def simple_shadow_map(shadow_map: vn.Texture2D, light: Light,
                      prog_coord: vn.vec2, pos: vn.vec3, normal: vn.vec3):
    light_dir = light.get_light_direction(pos)

    light_dir_norm = vn.normalize(light_dir)
    # float bias = 0.005
    bias = 0.005 * vn.tan(vn.acos(vn.dot(normal, light_dir_norm)))
    bias = vn.clamp(bias, 0, 0.01)
    # float bias = max(0.05 * (1.0 - dot(outNormal, light_dir_norm)), 0.005);
    visibility = 1.0
    if vn.texture(shadow_map, prog_coord).r < prog_coord.z - bias:
        # if(unpack(texture(shadowMap[0], progCoord.xy)) < progCoord.z - bias) {
        visibility = 0.0

    return visibility


def find_blocker(shadow_map: vn.Texture2D, light: Light, prog_coord: vn.vec2,
                 pos: vn.vec3, normal: vn.vec3):
    depth = 0.0
    blockers = 0
    light_dir = light.get_light_direction(pos)

    light_dir_norm = vn.normalize(light_dir)

    bias = 0.005 * vn.tan(vn.acos(vn.dot(normal, light_dir_norm)))
    bias = vn.clamp(bias, 0, 0.01)
    # bias = max(0.05 * (1.0 - dot(outNormal, light_dir_norm)), 0.005);

    texel_size = 1.0 / vn.texture_size(shadow_map, 0)

    for x in range(-1, 2):
        for y in range(-1, 2):
            # sample_depth = unpack(texture(shadowMap[0], progCoord.xy + vn.vec2(x, y) * texelSize));
            sample_depth = vn.texture(shadow_map,
                                      prog_coord + vn.vec2(x, y) * texel_size).x
            if sample_depth < prog_coord.z - bias:
                depth += sample_depth
                blockers += 1

    return depth / blockers if blockers > 0 else -1


# PCF
def PCF(shadow_map: vn.Texture2D, light: Light, prog_coord: vn.vec2,
        pos: vn.vec3, normal: vn.vec3, filter_size: float, rings_num: int,
        sample_num: int) -> float:
    light_dir = light.get_light_direction(pos)

    light_dir_norm = vn.normalize(light_dir)

    bias = 0.005 * vn.tan(vn.acos(vn.dot(normal, light_dir_norm)))
    bias = vn.clamp(bias, 0, 0.01)
    # bias = max(0.05 * (1.0 - dot(outNormal, light_dir_norm)), 0.005);

    # uniform_disk_samples(prog_coord, sample_num)
    samples = poisson_disk_samples(prog_coord, rings_num, sample_num)

    cur_depth = prog_coord.z
    shadow = 0.0
    for i in range(sample_num):
        # sampleDepth = unpack(texture(shadowMap[0], progCoord.xy + poissonDisk[i] * filter_size));
        sampleDepth = vn.texture(shadow_map,
                                 prog_coord + samples[i] * filter_size).x
        shadow += 0.0 if cur_depth - bias > sampleDepth else 1.0
    shadow /= sample_num
    return shadow


# PCSS
def PCSS(shadow_map: vn.Texture2D, light: Light, prog_coord: vn.vec2,
         pos: vn.vec3, normal: vn.vec3, rings_num: int,
         sample_num: int) -> float:
    avg_depth = find_blocker(shadow_map, light, prog_coord, pos, normal)
    if avg_depth == -1:
        return 1.0
    penumbra = (prog_coord.z - avg_depth) * LIGHT_WIDTH / avg_depth
    return PCF(shadow_map, light, prog_coord, pos, normal, penumbra, rings_num,
               sample_num)


def local_basis(normal: vn.vec3):
    sign_ = vn.sign(normal.z)
    if normal.z == 0.0:
        sign_ = 1.0

    a = -1.0 / (sign_ + normal.z)
    b = normal.x * normal.y * a
    b1 = vn.vec3(1.0 + sign_ * normal.x * normal.x * a, sign_ * b,
                 -sign_ * normal.x)
    b2 = vn.vec3(b, sign_ + normal.y * normal.y * a, -normal.y)
    return b1, b2


def apply_tangent_normal_map(normal_map: vn.Texture2D, tex_coord: vn.vec2,
                             normal: vn.vec3) -> vn.vec3:
    t, b = local_basis(normal)
    nt = vn.texture(normal_map, tex_coord).xyz * 2.0 - 1.0
    nt = vn.normalize(nt.x * t + nt.y * b + nt.z * normal)
    return nt


def calc_prog_coord(shadow_coord: vn.vec4):
    prog_coord = shadow_coord.xyz / shadow_coord.w
    prog_coord = prog_coord * 0.5 + 0.5
    return prog_coord

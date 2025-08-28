from engine.serializer import ParamField
from engine.render.shader.utils import Light, PCF, apply_tangent_normal_map, calc_prog_coord, DIRECTIONAL_LIGHT, POINT_LIGHT, SPOT_LIGHT
import engine.types as vn
from engine.dsl import Shader, GeneratorFactory

MAX_LIGHTS_NUM = 4
MAX_SHADOW_MAP = 4

NUM_SAMPLES = 20
BLOCKER_SEARCH_NUM_SAMPLES = NUM_SAMPLES
PCF_NUM_SAMPLES = NUM_SAMPLES
NUM_RINGS = 10

EPS = 1e-6
PI = 3.141592653589793
PI2 = 6.283185307179586
INV_PI = 0.31830988618
LIGHT_WIDTH = 0.04

# class BlinnPhong:
#     # vertex shader uniform
#     model = ParamField(dtype=vn.mat4, stage="vertex")
#     view = ParamField(dtype=vn.mat4, stage="vertex")
#     projection = ParamField(dtype=vn.mat4, stage="vertex")
#     light_mvp = ParamField(dtype=vn.mat4, stage="vertex")

#     # fragment shader uniform
#     lights = ParamField(dtype=vn.vector(MAX_LIGHTS_NUM, dtype=Light),
#                         stage="fragment")
#     camera_pos = ParamField(dtype=vn.vec3, stage="fragment")
#     shininess = ParamField(dtype=float, stage="fragment")
#     transparency = ParamField(dtype=float, stage="fragment")
#     strength = ParamField(dtype=float, stage="fragment")
#     emissive_factor = ParamField(dtype=vn.vec3, stage="fragment")
#     base_color_factor = ParamField(dtype=vn.vec4, stage="fragment")
#     light_id = ParamField(dtype=int, stage="fragment")
#     cascaded_level = ParamField(dtype=int, stage="fragment")

#     shadow_map = ParamField(dtype=vn.vector(MAX_SHADOW_MAP, vn.Texture2D),
#                             stage="fragment")
#     diffuse_map = ParamField(dtype=vn.Texture2D, stage="fragment")
#     ambient_map = ParamField(dtype=vn.Texture2D, stage="fragment")
#     normal_map = ParamField(dtype=vn.Texture2D, stage="fragment")
#     specular_map = ParamField(dtype=vn.Texture2D, stage="fragment")
#     emissive_map = ParamField(dtype=vn.Texture2D, stage="fragment")
#     occlusion_map = ParamField(dtype=vn.Texture2D, stage="fragment")

#     # vertex shader input
#     def vertex_shader(self, pos: vn.vec3, normal: vn.vec3, tex_coord: vn.vec2):
#         gl_Position = self.projection * self.view * self.model * vn.vec4(
#             pos, 1.0)
#         pos_transform = vn.vec4(self.model * vn.vec4(pos, 1.0)).xyz
#         normal_transformed = vn.mat3(vn.transpose(vn.inverse(
#             self.model))) * normal
#         shadow_coord = self.light_mvp * self.model * vn.vec4(pos, 1.0)
#         return pos_transform, normal_transformed, tex_coord, shadow_coord

#     # fragment shader input
#     def fragment_shader(self, pos: vn.vec3, normal: vn.vec3, tex_coord: vn.vec2,
#                         shadow_coord: vn.vec4):
#         visibility = 1.0
#         prog_coord = calc_prog_coord(shadow_coord)
#         texel_size = 1.0 / vn.texture_size(self.shadow_map[0], 0)
#         real_normal = apply_tangent_normal_map(self.normal_map, tex_coord,
#                                                normal)
#         # visibility = simpleShadowMap(progCoord, pos_normal)
#         visibility = PCF(self.shadow_map[0], self.lights[self.light_id],
#                          prog_coord, pos, real_normal, texel_size.x, NUM_RINGS,
#                          NUM_SAMPLES)
#         # visibility = PCSS(progCoord, pos_normal)
#         radiance = self.blinn_phong(pos, real_normal, tex_coord)
#         # color = pow(color / (color + vec3(1.0)), vec3(1.0 / 2.2))
#         # emissive_color = emissive_factor * texture(emissiveMap, texCoord).rgb

#         # occlusion_color = 1.0 - strength * texture(occlusionMap, texCoord).r;
#         # SSAO + Reflective + Emissive
#         # color = occlusion_color * (color + emissive_color);
#         color = vn.pow(radiance / (radiance + vn.vec3(1.0)), vn.vec3(1.0 / 2.2))
#         frag_color = vn.vec4(visibility * color, 1.0 - self.transparency)
#         # check whether result is higher than some threshold, if so, output as bloom threshold color
#         # brightness = dot(visibility * color, vec3(0.2126, 0.7152, 0.0722));
#         # if brightness > 1.0:
#         #     frag_color[1] = vec4(color, 1.0);
#         # else:
#         #     frag_color[1] = vec4(0.0, 0.0, 0.0, 1.0);
#         return frag_color

#     def calc_light_shading(self, light: Light, pos: vn.vec3, normal: vn.vec3,
#                            view_dir: vn.vec3, ka: vn.vec3, kd: vn.vec3,
#                            ks: vn.vec3) -> vn.vec3:

#         light_dir_norm = vn.normalize(light.get_light_direction(pos))
#         radiance = light.calc_radiance(pos)

#         color = kd
#         # vec3 pos_normal = outNormal;
#         diff = vn.max(vn.dot(light_dir_norm, normal), 0)
#         # color is like kd
#         Ld = color * radiance * diff

#         middle = vn.normalize(view_dir + light_dir_norm)
#         # vec3 La = outLa;
#         La = 0.1 * ka * color
#         Ls = ks * radiance * vn.pow(vn.max(vn.dot(middle, normal), EPS),
#                                     self.shininess)
#         return La + Ld + Ls


#     def blinn_phong(self, pos: vn.vec3, normal: vn.vec3,
#                     tex_coord: vn.vec2) -> vn.vec3:
#         view_dir = vn.normalize(self.camera_pos - pos)
#         # ambient, diffuse and specular color
#         ka = vn.pow(vn.texture(self.ambient_map, tex_coord).rgb, vn.vec3(2.2))
#         kd = vn.pow(vn.texture(self.diffuse_map, tex_coord).rgb, vn.vec3(2.2))
#         ks = vn.pow(vn.texture(self.specular_map, tex_coord).rgb, vn.vec3(2.2))
#         total_radiance = vn.vec3(0.0)
#         # calc all lights shading
#         for i in range(self.light_num):
#             total_radiance += self.calc_light_shading(self.lights[i], pos,
#                                                       normal, view_dir, ka, kd,
#                                                       ks)
#         return total_radiance
class MeshShader:
    # vertex shader input
    a_pos = ParamField(dtype=vn.vec3, tag="input", stage="vertex")
    a_normal = ParamField(dtype=vn.vec3, tag="input", stage="vertex")
    a_tex_coord = ParamField(dtype=vn.vec2, tag="input", stage="vertex")
    # vertex shader uniform
    model = ParamField(dtype=vn.mat4, tag="uniform", stage="vertex")
    view = ParamField(dtype=vn.mat4, tag="uniform", stage="vertex")
    projection = ParamField(dtype=vn.mat4, tag="uniform", stage="vertex")
    light_mvp = ParamField(dtype=vn.mat4, tag="uniform", stage="vertex")
    # default output of vertex stage
    # TODO: can be implicitly defined by the generator, but make user see it explicitly
    gl_Position = ParamField(dtype=vn.vec4, tag="builtin", stage="vertex")
    # fragment shader input
    v_pos = ParamField(dtype=vn.vec3, tag="varying", stage="vertex")
    v_normal = ParamField(dtype=vn.vec3, tag="varying", stage="vertex")
    v_tex_coord = ParamField(dtype=vn.vec2, tag="varying", stage="vertex")
    v_shadow_coord = ParamField(dtype=vn.vec4, tag="varying", stage="vertex")

    # vertex shader input
    def vertex_shader(self):
        # output of vertex stage
        self.gl_Position = self.projection @ self.view @ self.model @ vn.vec4(
            self.a_pos, 1.0)
        pos_transform = (self.model @ vn.vec4(self.a_pos, 1.0)).xyz
        normal_transformed = vn.mat3(vn.transpose(vn.inverse(
            self.model))) @ self.a_normal
        shadow_coord = self.light_mvp @ self.model @ vn.vec4(self.a_pos, 1.0)
        # output to next stage
        self.v_pos = pos_transform
        self.v_normal = normal_transformed
        self.v_tex_coord = self.a_tex_coord
        self.v_shadow_coord = shadow_coord


class BlinnPhongShader(MeshShader):

    # fragment shader uniform
    lights = ParamField(dtype=vn.array(MAX_LIGHTS_NUM, dtype=Light),
                        tag="uniform",
                        stage="fragment")
    camera_pos = ParamField(dtype=vn.vec3, tag="uniform", stage="fragment")
    shininess = ParamField(dtype=float, tag="uniform", stage="fragment")
    transparency = ParamField(dtype=float, tag="uniform", stage="fragment")
    strength = ParamField(dtype=float, tag="uniform", stage="fragment")
    emissive_factor = ParamField(dtype=vn.vec3, tag="uniform", stage="fragment")
    base_color_factor = ParamField(dtype=vn.vec4,
                                   tag="uniform",
                                   stage="fragment")
    light_id = ParamField(dtype=int, tag="uniform", stage="fragment")
    cascaded_level = ParamField(dtype=int, tag="uniform", stage="fragment")

    shadow_map = ParamField(dtype=vn.vector(MAX_SHADOW_MAP, vn.Texture2D),
                            tag="uniform",
                            stage="fragment")
    diffuse_map = ParamField(dtype=vn.Texture2D,
                             tag="uniform",
                             stage="fragment")
    ambient_map = ParamField(dtype=vn.Texture2D,
                             tag="uniform",
                             stage="fragment")
    normal_map = ParamField(dtype=vn.Texture2D, tag="uniform", stage="fragment")
    specular_map = ParamField(dtype=vn.Texture2D,
                              tag="uniform",
                              stage="fragment")
    emissive_map = ParamField(dtype=vn.Texture2D,
                              tag="uniform",
                              stage="fragment")
    occlusion_map = ParamField(dtype=vn.Texture2D,
                               tag="uniform",
                               stage="fragment")

    frag_color = ParamField(dtype=vn.vec4, tag="output", stage="fragment")

    def fragment_shader(self):
        real_normal = apply_tangent_normal_map(self.normal_map,
                                               self.v_tex_coord, self.v_normal)

        self.frag_color = vn.vec4(1.0, 0.0, 0.0, 1.0)

    def local_func(self, normal: vn.vec3):
        return self.shininess * (self.v_pos + normal)


if __name__ == "__main__":
    GeneratorFactory.emit_code(BlinnPhongShader, "gles")
    # for stage, code in glsl.items():
    #     print(f"// --- {stage} ---")
    #     print(code)

#version 330 core

struct Light {
    vec3 position;      // point light and spot light
    vec3 direction;     // diretional light and spot light
    vec3 intensity;     // point light and spot light
    vec3 radiance;      // diretional light
    float cutoff;       // spot light
    float outer_cutoff; // spot light
    // attenuation param
    float constant;     // point light and spot light
    float linear;       // point light and spot light
    float quadratic;    // point light and spot light
    int type;           // all lights
};

uniform Light light;
uniform vec3 cameraPos;
uniform sampler2D albedoMap;
uniform sampler2D positionMap;
uniform sampler2D normalMap;
uniform sampler2D shadowMap;

out vec4 FragColor;

// in vec3 texCoord;
in vec3 outPos;

#define POINT_LIGHT             0
#define DIRECTIONAL_LIGHT       1
#define SPOT_LIGHT              2

vec3 calcLightShading(vec3 pos_normal, vec3 shadingPos, vec3 view_dir, vec3 ka, vec3 kd, vec3 ks) {
    vec3 light_dir_norm = vec3(0.0);
    vec3 radiance = vec3(0.0);
    if (light.type == POINT_LIGHT) {
        vec3 light_dir = light.position - shadingPos;
        light_dir_norm = normalize(light_dir);
        float r_square = dot(light_dir, light_dir);
        // attenuation
        float distance = length(light_dir);
        radiance = light.intensity / (light.constant + light.linear * distance + light.quadratic * r_square);
    }
    else if (light.type == DIRECTIONAL_LIGHT) {
        light_dir_norm = normalize(-light.direction);
        radiance = light.radiance;
    } else if (light.type == SPOT_LIGHT) {
        // spotlight (soft edges)
        vec3 light_dir = light.position - shadingPos;
        light_dir_norm = normalize(light_dir);
        float theta = dot(light_dir_norm, normalize(-light.direction));
        float r_square = dot(light_dir, light_dir);
        float epsilon = (light.cutoff - light.outer_cutoff);
        float factor = clamp((theta - light.outer_cutoff) / epsilon, 0.0, 1.0);
        float distance = length(light_dir);
        radiance = (factor * light.intensity) / (light.constant + light.linear * distance + light.quadratic * r_square);
    }
    vec3 color = kd;
    // vec3 pos_normal = outNormal;
    float diff = max(dot(light_dir_norm, pos_normal), 0);
    // color is like kd
    vec3 Ld = color * radiance * diff;

    vec3 middle = normalize(view_dir + light_dir_norm);
    // vec3 La = outLa;
    vec3 La = 0.1 * ka * color;
    // vec3 Ls = ks * radiance * pow(max(dot(middle, pos_normal), 0), shininess);
    return La + Ld;
    // return La + Ld + Ls;
}

vec3 blinnPhong(vec3 pos_normal, vec3 shadingPos, vec2 texCoord) {
    vec3 view_dir = normalize(cameraPos - shadingPos);
    // ambient, diffuse and specular color
    // The G-buffer stores linear albedo: the geometry pass samples rgba8_srgb color maps.
    vec3 kd = texture(albedoMap, texCoord).rgb;
    vec3 ka = 0.05 * kd;
    vec3 ks = vec3(0.0);
    // calc all lights shading
    vec3 total_radiance = calcLightShading(pos_normal, shadingPos, view_dir, ka, kd, ks);
    return total_radiance;
}

vec2 CalcTexCoord(vec2 screen_size) {
    return gl_FragCoord.xy / screen_size;
}

void main() {
    vec2 screen_size = textureSize(positionMap, 0);
    vec2 texCoord = CalcTexCoord(screen_size);

    vec3 normal = texture(normalMap, texCoord).rgb;
    float visibility = texture(shadowMap, texCoord).r;
    vec3 shadingPos = texture(positionMap, texCoord).rgb;
    vec3 radiance = blinnPhong(normal, shadingPos, texCoord);
    vec3 color = pow(radiance / (radiance + vec3(1.0)), vec3(1.0 / 2.2));
    FragColor = vec4(visibility * color, 1.0);
}
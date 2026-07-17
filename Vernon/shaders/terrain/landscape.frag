#version 330 core

out vec4 frag_color;
in vec2 frag_uv;

#define LAYER_NUM 5
uniform sampler2D layer_weight_map;
uniform sampler2D water_mask_map;
uniform sampler2D layer_map[LAYER_NUM];

void main()
{
    vec4 weights = texture(layer_weight_map, frag_uv).rgba;
    float mask = texture(water_mask_map, frag_uv).r;

    vec3 dirt = texture(layer_map[0], frag_uv).rgb;
    vec3 pavement = texture(layer_map[1], frag_uv).rgb;
    vec3 grass = texture(layer_map[2], frag_uv).rgb;
    vec3 sand = texture(layer_map[3], frag_uv).rgb;
    vec3 water = texture(layer_map[4], frag_uv).rgb;

    vec3 landscape = weights.r * dirt + weights.g * pavement + weights.b * grass + weights.a * sand;

    frag_color = vec4(mix(landscape, water, mask), 1.0);
}
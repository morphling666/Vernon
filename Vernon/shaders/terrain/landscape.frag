#version 330 core

out vec4 frag_color;
in vec2 frag_uv;

uniform sampler2D layer_weight_map;
uniform sampler2D water_mask_map;
// Layers in the order of textures/landscape/layers: dirt, pavement, grass, sand, water.
uniform sampler2DArray layer_maps;

void main()
{
    vec4 weights = texture(layer_weight_map, frag_uv).rgba;
    float mask = texture(water_mask_map, frag_uv).r;

    vec3 dirt = texture(layer_maps, vec3(frag_uv, 0.0)).rgb;
    vec3 pavement = texture(layer_maps, vec3(frag_uv, 1.0)).rgb;
    vec3 grass = texture(layer_maps, vec3(frag_uv, 2.0)).rgb;
    vec3 sand = texture(layer_maps, vec3(frag_uv, 3.0)).rgb;
    vec3 water = texture(layer_maps, vec3(frag_uv, 4.0)).rgb;

    vec3 landscape = weights.r * dirt + weights.g * pavement + weights.b * grass + weights.a * sand;

    frag_color = vec4(mix(landscape, water, mask), 1.0);
}
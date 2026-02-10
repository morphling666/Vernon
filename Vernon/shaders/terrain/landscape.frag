#version 330 core

out vec4 frag_color;
in vec2 frag_uv;

#define MAX_LAYER 4
// uniform sampler2D height_map;
uniform sampler2D layer_weight[MAX_LAYER];
uniform sampler2D layer_map[MAX_LAYER];

void main()
{
    // vec3 color = vec3(0.0);
    // for (int i = 0; i < MAX_LAYER; ++i) {
    //     float w = texture(layer_weight[i], frag_uv).r;
    //     color += w * texture(layer_map[i], frag_uv).rgb;
    // }
    vec3 color = texture(layer_map[0], frag_uv).rgb;
    // vec3 color = vec3(texture(height_map, frag_uv).r,0,0);
    frag_color = vec4(color, 1.0);
}
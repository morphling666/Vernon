#version 330 core

layout (location = 0) in vec2 uv;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;

uniform sampler2D height_map;

uniform vec3 relative_offset;

uniform mat3 enu_basis;
uniform float chunk_size;
uniform float height_min;
uniform float height_max;

out vec2 frag_uv;

void main()
{
    // local coordinates centered on chunk
    vec2 local_xy = uv * chunk_size;

    float h = height_min + texture(height_map, uv).r * (height_max - height_min);

    vec3 local_pos = vec3(local_xy, h);

    // vec3 world_pos = relative_offset + enu_basis * local_pos;
    vec3 world_pos = relative_offset + local_pos;

    frag_uv = uv;
    gl_Position = projection * view * model * vec4(world_pos, 1.0);
    // gl_Position = vec4(2*uv-1,0.0, 1.0);
}

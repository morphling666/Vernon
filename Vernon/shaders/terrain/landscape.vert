#version 330 core

layout (location = 0) in vec2 uv;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;

uniform sampler2D height_map;

uniform vec3 relative_offset;

uniform mat3 local_to_anchor;
uniform float chunk_size;
uniform float height_min;
uniform float height_max;

out vec2 frag_uv;

void main()
{
    // local coordinates centered on chunk
    vec2 local_xy = (uv-0.5) * chunk_size*1.3;

    float h = height_min + texture(height_map, uv).r * (height_max - height_min);

    vec3 local_pos = vec3(local_xy, h);

    vec3 world_pos = relative_offset + local_to_anchor * local_pos;
    // vec3 world_pos = relative_offset + local_pos;

    frag_uv = uv;
    gl_Position = projection * view * model * vec4(world_pos, 1.0);
}

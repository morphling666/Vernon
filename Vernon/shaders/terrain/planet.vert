#version 330 core

layout (location = 0) in vec2 uv;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;

uniform sampler2D height_map;

uniform vec3 anchor_dir;
uniform mat3 anchor_basis;
uniform float anchor_height;
uniform float planet_radius;

uniform int face_id;
uniform int lod;
uniform int u_idx;
uniform int v_idx;

uniform float height_min;
uniform float height_max;

out vec2 frag_uv;

const mat3 permute_matrix[6] = mat3[6](

    mat3(0,1,0,  0,0,1,  1,0,0),  // +X
    mat3(0,-1,0, 0,0,1, -1,0,0),  // -X
    mat3(-1,0,0, 0,0,1,  0,1,0),  // +Y
    mat3(1,0,0,  0,0,-1, 0,1,0),  // -Y
    mat3(0,1,0, -1,0,0,  0,0,1),  // +Z
    mat3(0,1,0,  1,0,0,  0,0,-1)  // -Z
);

vec3 cubeUVToXYZ(int fid, vec2 ab) {
    return permute_matrix[fid] * vec3(ab, 1.0);
}

void main()
{
    // local coordinates centered on chunk
    int tiles = (1 << lod);
    float size_per_tile = 2.0 / float(tiles);
    vec2 base_uv = vec2(-1.0 + size_per_tile * float(u_idx), -1.0 + size_per_tile * float(v_idx));
    vec2 local_uv = size_per_tile * uv;

    vec3 dir = normalize(cubeUVToXYZ(face_id, base_uv + local_uv));

    float h = height_min + texture(height_map, uv).r * (height_max - height_min);
    // world_offset = dir * (planet_radius + h) - anchor_dir * (planet_radius + anchor_height)
    vec3 first_term = (dir - anchor_dir) * planet_radius;
    vec3 second_term = h * dir - anchor_dir * anchor_height;
    // transform to anchor frame
    vec3 relative_pos = transpose(anchor_basis) * (first_term + second_term);

    frag_uv = uv;
    gl_Position = projection * view * model * vec4(relative_pos, 1.0);
}

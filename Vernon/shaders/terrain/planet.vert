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

    float tiles = float(1 << lod);

    vec2 cube_uv = (vec2(float(u_idx), float(v_idx)) + uv) / tiles;

    vec2 dir_uv = cube_uv * 2.0 - 1.0;

    vec3 dir = normalize(cubeUVToXYZ(face_id, dir_uv));

    float h = height_min + texture(height_map, uv).r * (height_max - height_min);
    // world_offset = dir * (planet_radius + h) - anchor_dir * (planet_radius + anchor_height)
    vec3 first_term = (dir - anchor_dir) * planet_radius;
    vec3 second_term = h * dir - anchor_dir * anchor_height;
    // transform to anchor frame
    vec3 relative_pos = transpose(anchor_basis) * (first_term + second_term);

    frag_uv = uv;
    gl_Position = projection * view * model * vec4(relative_pos, 1.0);
}

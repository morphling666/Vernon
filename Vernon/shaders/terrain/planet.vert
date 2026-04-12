#version 330 core

layout (location = 0) in vec3 uv_skirt;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;

uniform sampler2D height_map;

uniform mat3 anchor_basis;
uniform float planet_radius;
uniform float skirt_depth;
uniform vec3 chunk_center_dir;
uniform vec3 chunk_origin;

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
    vec2 uv = uv_skirt.xy;
    float drop = uv_skirt.z * skirt_depth;

    float tiles = float(1 << lod);

    vec2 cube_uv = (vec2(float(u_idx), float(v_idx)) + uv) / tiles;

    vec2 dir_uv = cube_uv * 2.0 - 1.0;

    vec3 dir = normalize(cubeUVToXYZ(face_id, dir_uv));

    float h = height_min + texture(height_map, uv).r * (height_max - height_min);

    // Vertex offset from chunk center in ECEF (both directions are nearby, so
    // the subtraction retains full float precision — no catastrophic cancellation).
    // chunk_origin absorbs the large (chunk_center - anchor) subtraction, which
    // was computed in double precision on the CPU.
    // Skirt vertices are pushed toward the planet center by `drop`.
    vec3 vertex_from_chunk = (dir - chunk_center_dir) * planet_radius + (h - drop) * dir;
    vec3 relative_pos = chunk_origin + transpose(anchor_basis) * vertex_from_chunk;

    frag_uv = uv;
    gl_Position = projection * view * model * vec4(relative_pos, 1.0);
}

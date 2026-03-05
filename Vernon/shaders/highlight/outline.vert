#version 330 core

layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 inNormal;
layout (location = 2) in mat4 transform;

uniform mat4 view;
uniform mat4 projection;
uniform float outline_width;

void main()
{
    vec3 expanded = aPos + inNormal * outline_width;
    gl_Position = projection * view * transform * vec4(expanded, 1.0);

}
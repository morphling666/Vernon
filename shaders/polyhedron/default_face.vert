#version 330 core

layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 center;
layout (location = 2) in vec3 inNormal;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;

out highp vec3 outNormal;
out highp vec3 outPos;

void main()
{
    vec3 pos = 1 * (aPos - center) + center;
    outNormal = inNormal;
    outPos = pos;
    gl_Position = projection * view * model * vec4(pos, 1.0);
}

#version 330 core

layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 inNormal;
out vec3 outNormal;

uniform mat4 model;

uniform mat4 view;

uniform mat4 projection;

void main()
{
    gl_Position = projection * view * model * vec4(aPos.x, aPos.y, aPos.z, 1.0);
    outNormal = vec4(model * vec4(inNormal, 1.0)).xyz;
}

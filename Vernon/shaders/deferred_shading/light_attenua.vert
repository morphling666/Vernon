#version 330 core
layout (location = 0) in vec3 aPos;
// layout (location = 1) in vec3 inNormal;
// layout (location = 2) in vec2 inTex;
// layout (location = 3) in vec3 inLa;
// layout (location = 4) in vec4 weight;
// layout (location = 5) in float jointSize;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;


void main() {
    gl_Position = projection * view * model * vec4(aPos, 1.0);
}
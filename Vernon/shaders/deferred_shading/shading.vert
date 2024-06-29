#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 inNormal;
layout (location = 2) in vec2 inTex;
layout (location = 3) in vec3 inLa;
layout (location = 4) in vec4 weight;
layout (location = 5) in float jointSize;

uniform mat4 view;
uniform mat4 projection;

// out vec3 texCoord;
out vec3 outPos;

void main() {
    gl_Position = projection * view * vec4(aPos, 1.0);
    // texCoord = gl_Position.xyz / gl_Position.w;
    // texCoord = texCoord * 0.5 + 0.5;
    outPos = aPos;
}
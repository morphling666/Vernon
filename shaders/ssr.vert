#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 inNormal;
layout (location = 2) in vec2 inTex;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;
uniform mat4 lightMVP;


out mat4 worldToScreen;
out vec4 worldPos;
out vec2 texCoord;

void main(void) {
    vec4 posWorld = model * vec4(aPos, 1.0);
    worldPos = posWorld.xyzw / posWorld.w;
    worldToScreen = projection * view;
    texCoord = inTex;
    gl_Position = projection * view * model * vec4(aPos, 1.0);
}

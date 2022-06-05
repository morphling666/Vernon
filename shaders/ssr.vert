#version 330 core
layout (location = 0) in vec3 aPos;

uniform mat4 uModelMatrix;
uniform mat4 uViewMatrix;
uniform mat4 uProjectionMatrix;
uniform mat4 uLightMVP;


out mat4 vWorldToScreen;
out vec4 vPosWorld;


void main(void) {
    vec4 posWorld = uModelMatrix * vec4(aPos, 1.0);
    vPosWorld = posWorld.xyzw / posWorld.w;
    vWorldToScreen = uProjectionMatrix * uViewMatrix;

    gl_Position = uProjectionMatrix * uViewMatrix * uModelMatrix * vec4(aPos, 1.0);
}

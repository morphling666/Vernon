#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 inNormal;
layout (location = 2) in vec2 inTex;
layout (location = 3) in vec3 inLa;
layout (location = 4) in vec4 weight;
layout (location = 5) in float jointSize;

uniform mat4 lightMVP;
uniform mat4 model;
// out vec4 shadowPos;

void main() {
    gl_Position = lightMVP * model * vec4(aPos, 1.0f);
    // shadowPos = gl_Position;
}

#version 330 core
layout (location = 0) in vec3 aPos;

uniform mat4 lightMVP;
// out vec4 shadowPos;

void main() {
    gl_Position = lightMVP * vec4(aPos, 1.0f);
    // shadowPos = gl_Position;
}

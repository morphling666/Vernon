#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in mat4 transform;

uniform mat4 lightMVP;
// uniform mat4 model;
// out vec4 shadowPos;

void main() {
    gl_Position = lightMVP * transform * vec4(aPos, 1.0f);
    // shadowPos = gl_Position;
}

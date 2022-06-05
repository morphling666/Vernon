#version 330 core

out vec4 FragColor;

in vec3 TexCoord;

uniform samplerCube cubeMap;

void main() {
    FragColor = texture(cubeMap, TexCoord);
}


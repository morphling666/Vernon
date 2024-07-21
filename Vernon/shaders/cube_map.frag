#version 330 core

out vec4 FragColor[2];

in vec3 TexCoord;

uniform samplerCube cubeMap;

void main() {
    FragColor[0] = texture(cubeMap, TexCoord);
    float brightness = dot(FragColor[0].rgb, vec3(0.2126, 0.7152, 0.0722));
    if(brightness > 1.0)
        FragColor[1] = FragColor[0];
    else
        FragColor[1] = vec4(0.0, 0.0, 0.0, 1.0);
}


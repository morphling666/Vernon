#version 330 core
out vec4 FragColor;

in vec3 outheat;

void main()
{
    vec3 color = vec3(outheat.x, 0.0, 0.0);
    FragColor = vec4(color, 1.0f);
}

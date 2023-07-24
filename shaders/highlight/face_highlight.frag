#version 330 core
out vec4 FragColor;
uniform vec3 color;

void main()
{
    int x = int(gl_FragCoord.x);
    int y = int(gl_FragCoord.y);
    int stride = 16;
    int radius = 4;
    if (x % stride < radius && y % stride < radius)
        FragColor = vec4(color, 1.0f);
    else {
        discard;
    }
}

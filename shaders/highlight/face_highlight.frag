#version 330 core
out vec4 FragColor;

void main()
{
    int x = int(gl_FragCoord.x);
    int y = int(gl_FragCoord.y);
    int stride = 16;
    int radius = 4;
    if (x % stride < radius && y % stride < radius)
        FragColor = vec4(1.0f, 0.56f, 0.0f, 1.0f);
    else {
        discard;
    }
}

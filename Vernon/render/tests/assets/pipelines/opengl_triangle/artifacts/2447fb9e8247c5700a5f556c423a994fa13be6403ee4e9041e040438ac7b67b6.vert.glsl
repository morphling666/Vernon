#version 330

layout(location = 0) in vec2 triangle_vertex_arg_0;

void main()
{
    gl_Position = vec4(triangle_vertex_arg_0 + vec2(0.100000001490116119384765625, 0.0), 0.0, 1.0);
}


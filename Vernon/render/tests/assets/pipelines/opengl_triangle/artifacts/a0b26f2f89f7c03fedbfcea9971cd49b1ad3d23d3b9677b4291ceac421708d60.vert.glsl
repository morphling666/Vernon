#version 330

layout(location = 0) in vec2 triangle_vertex_arg_0;

void main()
{
    gl_Position = vec4(triangle_vertex_arg_0, 0.0, 1.0);
}


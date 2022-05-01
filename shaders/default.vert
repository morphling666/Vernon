#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 inNormal;
layout (location = 2) in vec2 inTex;
out vec3 outNormal;
out vec3 outPos;
out vec2 texCoord;

uniform mat4 model;

uniform mat4 view;

uniform mat4 projection;

void main()
{
    gl_Position = projection * model * view * vec4(aPos, 1.0);
	outNormal = inNormal;
	outPos = aPos;
	texCoord = inTex;
}

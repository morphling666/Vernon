#version 330 core

layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 inNormal;
out vec3 outNormal;
uniform mat4 transform;
void main()
{
	gl_Position = transform*vec4(aPos.x, aPos.y, aPos.z, 1.0);
	//gl_Position = vec4(aPos.x, aPos.y, aPos.z, 1.0);
	outNormal = inNormal;
}
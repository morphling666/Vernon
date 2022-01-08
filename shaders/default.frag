#version 330 core
in vec3 outNormal;
out vec4 FragColor;

void main()
{
	FragColor = vec4(outNormal, 1.0f);
	//FragColor = vec4(1.0f, 0.0f, 0.0f, 1.0f);
}

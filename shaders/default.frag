#version 330 core

uniform vec3 ka;
uniform vec3 kd;
uniform vec3 ks;
uniform vec3 lightPos;
uniform vec3 cameraPos;
uniform float intensity;

in vec3 outNormal;
in vec3 outPos;
out vec4 FragColor;

void main()
{
	vec3 light_dir = lightPos - outPos;
	vec3 light_dir_norm = normalize(light_dir);
	float r_square = dot(light_dir, light_dir);
	float diff = max(dot(light_dir_norm, outNormal), 0);
	//float diff = max(dot(outNormal, outNormal), 0);
	vec3 Ld = kd * intensity/r_square * diff;
	vec3 view_norm = normalize(cameraPos - outPos);
	vec3 middle = normalize(view_norm + light_dir_norm);
	vec3 La = ka * vec3(10, 10, 10);
	vec3 Ls = ks * intensity/r_square * pow(max(dot(middle, outNormal), 0), 150);
	//FragColor = vec4(outNormal, 1.0f);
	FragColor = vec4(Ld + Ls + La, 1.0);
}

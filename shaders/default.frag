#version 330 core

uniform vec3 ka;
uniform vec3 kd;
uniform vec3 ks;
uniform vec3 lightPos;
uniform vec3 cameraPos;
uniform float intensity;
uniform int textureSample;

in vec3 outNormal;
in vec3 outPos;
in vec2 texCoord;
out vec4 FragColor;

uniform sampler2D sampler;

void main()
{
	vec3 color;
	if (textureSample == 1) {
		color = pow(texture(sampler, texCoord).rgb, vec3(2.2));
	} else {
		color = kd;
	}
	vec3 light_dir = lightPos - outPos;
	vec3 light_dir_norm = normalize(light_dir);
	float r_square = dot(light_dir, light_dir);
	float diff = max(dot(light_dir_norm, outNormal), 0);
	vec3 Ld = color * intensity/r_square * diff;
	vec3 view_norm = normalize(cameraPos - outPos);
	vec3 middle = normalize(view_norm + light_dir_norm);
	vec3 La = 0.4 * ka * color;
	vec3 Ls = ks * intensity/r_square * pow(max(dot(middle, outNormal), 0), 35.0);
	FragColor = vec4(pow((Ld + Ls + La), vec3(1.0/2.2)), 1.0);
}

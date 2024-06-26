#version 330 core
out vec4 FragColor[2];

in vec2 TexCoords;

uniform sampler2D scene;
uniform sampler2D bloomBlur;
uniform float exposure;
uniform float bloomStrength = 0.04f;
uniform int programChoice;

vec3 bloom_none()
{
    vec3 hdrColor = texture(scene, TexCoords).rgb;
    return hdrColor;
}

vec3 bloom_old()
{
    vec3 hdrColor = texture(scene, TexCoords).rgb;
    vec3 bloomColor = texture(bloomBlur, TexCoords).rgb;
    return hdrColor + bloomColor; // additive blending
}

vec3 bloom_new()
{
    vec3 hdrColor = texture(scene, TexCoords).rgb;
    vec3 bloomColor = texture(bloomBlur, TexCoords).rgb;
    return mix(hdrColor, bloomColor, bloomStrength); // linear interpolation
}

void main()
{
    // to bloom or not to bloom
    vec3 result = vec3(0.0);
    // switch (programChoice)
    // {
    // case 1: result = bloom_none(); break;
    // case 2: result = bloom_old(); break;
    // case 3: result = bloom_new(); break;
    // default:
    //     result = bloom_none(); break;
    // }
    result = bloom_new();
    // result = texture(scene, TexCoords).rgb;
    // tone mapping
    result = vec3(1.0) - exp(-result * exposure);
    // result = result / (result + vec3(1.0));
    // also gamma correct while we're at it
    const float gamma = 2.2;
    result = pow(result, vec3(1.0 / gamma));
    FragColor[0] = vec4(result, 1.0);
    FragColor[1] = vec4(result, 1.0);
}
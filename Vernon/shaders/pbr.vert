#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 inNormal;
layout (location = 2) in vec2 inTex;
layout (location = 3) in mat4 transform;
//layout (std140) uniform Matrices
//{
//    mat4 jointMatrix[256];
//};

out highp vec3 outNormal;
out highp vec3 outPos;
out highp vec2 texCoord;
out highp vec4 ShadowCoord;
out highp vec3 outLa;


uniform mat4 view;

uniform mat4 projection;

uniform mat4 lightMVP;

//uniform mat3 bindPosMatrix;
//uniform mat3 boneMatrix;
//uniform mat3 invbindPosMatrix;

//uniform int jointSize;

void main()
{
    gl_Position = projection * view * transform * vec4(aPos, 1.0);
    outNormal = mat3(transpose(inverse(transform))) * inNormal;
    outPos = vec4(transform * vec4(aPos, 1.0)).xyz;
    texCoord = inTex;
    ShadowCoord = lightMVP * transform * vec4(aPos, 1.0);
    // outLa = inLa;
    outLa = vec3(1.0);
}

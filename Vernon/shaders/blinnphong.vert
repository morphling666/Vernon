#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 inNormal;
layout (location = 2) in vec2 inTex;
layout (location = 3) in vec3 inLa;
layout (location = 4) in vec4 weight;
layout (location = 5) in float jointSize;
//layout (std140) uniform Matrices
//{
//    mat4 jointMatrix[256];
//};

out highp vec3 outNormal;
out highp vec3 outPos;
out highp vec2 texCoord;
out highp vec4 ShadowCoord;
out highp vec3 outLa;

uniform mat4 model;

uniform mat4 view;

uniform mat4 projection;

uniform mat4 lightMVP;

//uniform mat3 bindPosMatrix;
//uniform mat3 boneMatrix;
//uniform mat3 invbindPosMatrix;

//uniform int jointSize;

void main()
{
    mat4 skinMatrix = mat4(1.0);
//    skinMatrix = weight.x * skinMatrix + weight.y * skinMatrix +
//            weight.z * skinMatrix + weight.w * skinMatrix;
//    skinMatrix = jointSize * skinMatrix;
//    skinMatrix = mat4(1.0);
    gl_Position = projection * view * model * skinMatrix * vec4(aPos, 1.0);
    // outNormal = vec4(model * skinMatrix * vec4(inNormal, 0.0)).xyz;
    outNormal = mat3(transpose(inverse(model))) * inNormal;
    outPos = vec4(model * skinMatrix * vec4(aPos, 1.0)).xyz;
    texCoord = inTex;
    ShadowCoord = lightMVP * model * vec4(aPos, 1.0);
    // outLa = inLa;
    outLa = vec3(1.0);
}

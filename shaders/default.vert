#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 inNormal;
layout (location = 2) in vec2 inTex;
layout (location = 3) in vec3 inLa;

#define MAX_JOINT_SIZE  10

out highp vec3 outNormal;
out highp vec3 outPos;
out highp vec2 texCoord;
out highp vec4 ShadowCoord;
out highp vec3 outLa;

uniform mat4 model;

uniform mat4 view;

uniform mat4 projection;

uniform mat4 depthMVP;

//uniform float weight[MAX_JOINT_SIZE];

//uniform mat3 bindPosMatrix;
//uniform mat3 boneMatrix;
//uniform mat3 invbindPosMatrix;

//uniform int jointSize;

void main()
{
//    vec3 local_pos = bindPosMatrix * vec4(model * aPos).xyz;
//    for(int i = 0; i < jointSize; ++i) {
//        local_pos += weight[i] * boneMatrix * local_pos;
//    }
//    vec3 transformed_pos = invbindPosMatrix * local_pos;
    gl_Position = projection * view * model * vec4(aPos, 1.0);
    outNormal = vec4(model * vec4(inNormal, 0.0)).xyz;
    //outNormal = inNormal;
    outPos = vec4(model * vec4(aPos, 1.0)).xyz;
    texCoord = inTex;
    ShadowCoord = depthMVP * vec4(aPos, 1.0);
    outLa = inLa;
}

#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 inNormal;
layout (location = 2) in vec2 inTex;
layout (location = 3) in vec3 inLa;

out highp vec3 outNormal;
out highp vec3 outPos;
out highp vec2 texCoord;
out highp vec4 ShadowCoord;
out highp vec3 outLa;

uniform mat4 model;

uniform mat4 view;

uniform mat4 projection;

uniform mat4 depthMVP;

void main()
{
    gl_Position = projection * view * model * vec4(aPos, 1.0);
    outNormal = vec4(model * vec4(inNormal, 0.0)).xyz;
    //outNormal = inNormal;
    outPos = vec4(model * vec4(aPos, 1.0)).xyz;
    texCoord = inTex;
    ShadowCoord = depthMVP * vec4(aPos, 1.0);
    outLa = inLa;
}

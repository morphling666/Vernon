#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 inNormal;
layout (location = 2) in vec2 inTex;
layout (location = 3) in vec4 weight;
layout (location = 4) in ivec4 jointId;
layout (location = 5) in mat4 transform;

out highp vec3 outNormal;
out highp vec3 outPos;
out highp vec2 texCoord;
out highp vec4 ShadowCoord;
out highp vec3 outLa;

uniform mat4 view;

uniform mat4 projection;

uniform mat4 lightMVP;

uniform samplerBuffer boneTexture;
uniform int bonesPerInstance;

mat4 getBone(int instanceId, int boneId) {
    if (boneId == -1) {
        return mat4(0.0);
    }
    int base = instanceId * bonesPerInstance * 4;
    int idx = base + boneId * 4;

    return mat4(
        texelFetch(boneTexture, idx + 0),
        texelFetch(boneTexture, idx + 1),
        texelFetch(boneTexture, idx + 2),
        texelFetch(boneTexture, idx + 3)
    );
}

void main()
{
    int iid = gl_InstanceID;

    vec4 w = weight / (weight.x + weight.y + weight.z + weight.w);

    mat4 skin =
          w.x * getBone(iid, jointId.x)
        + w.y * getBone(iid, jointId.y)
        + w.z * getBone(iid, jointId.z)
        + w.w * getBone(iid, jointId.w);

    mat4 modelSkin = transform * skin;

    vec4 pos = modelSkin * vec4(aPos, 1.0);

    gl_Position = projection * view * pos;

    vec3 skinnedNormal = mat3(skin) * inNormal;
    outNormal = normalize(mat3(transform) * skinnedNormal);

    outPos = pos.xyz;
    texCoord = inTex;
    ShadowCoord = lightMVP * pos;
    outLa = vec3(1.0);
}
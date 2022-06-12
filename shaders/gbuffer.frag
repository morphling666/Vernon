#version 330 core
layout (location = 0) out vec4 FragData0;
layout (location = 1) out vec4 FragData1;
layout (location = 2) out vec4 FragData2;
layout (location = 3) out vec4 FragData3;
layout (location = 4) out vec4 FragData4;

uniform sampler2D Kd;
uniform sampler2D Nt;
uniform sampler2D ShadowMap;

//out vec4 FragData[5];

in vec4 ShadowCoord;

in highp vec2 TextureCoord;
in highp vec3 outNormal;
in highp vec4 outPos;
in highp float outDepth;

float unpack(vec4 rgbaDepth) {
    const vec4 bitShift = vec4(1.0, 1.0/256.0, 1.0/(256.0*256.0), 1.0/(256.0*256.0*256.0));
    return dot(rgbaDepth, bitShift);
}

float SimpleShadowMap(vec3 posWorld,float bias){
    vec3 progCoord = ShadowCoord.xyz / ShadowCoord.w;
    progCoord = progCoord * 0.5 + 0.5;
    float depthSM = unpack(texture(ShadowMap, progCoord.xy));
    float depth = progCoord.z;// * 100.0;
    float vis = 1.0;
    if(depthSM < depth - bias)
        vis = 0.1;
    return vis;
}

void LocalBasis(vec3 n, out vec3 b1, out vec3 b2) {
    float sign_ = sign(n.z);
    if (n.z == 0.0) {
        sign_ = 1.0;
    }
    float a = -1.0 / (sign_ + n.z);
    float b = n.x * n.y * a;
    b1 = vec3(1.0 + sign_ * n.x * n.x * a, sign_ * b, -sign_ * n.x);
    b2 = vec3(b, sign_ + n.y * n.y * a, -n.y);
}

vec3 ApplyTangentNormalMap() {
    vec3 t, b;
    LocalBasis(outNormal, t, b);
    vec3 nt = texture(Nt, TextureCoord).xyz * 2.0 - 1.0;
    nt = normalize(nt.x * t + nt.y * b + nt.z * outNormal);
    return nt;
}

void main() {
    vec3 kd = texture(Kd, TextureCoord).rgb;
//    FragData[0] = vec4(kd, 1.0);
//    FragData[1] = vec4(vec3(outDepth), 1.0);
//    FragData[2] = vec4(ApplyTangentNormalMap(), 1.0);
//    FragData[3] = vec4(vec3(SimpleShadowMap(outPos.xyz, 1e-4)), 1.0);
//    FragData[4] = outPos;
    FragData0 = vec4(kd, 1.0);
    FragData1 = vec4(vec3(outDepth), 1.0);
    FragData2 = vec4(ApplyTangentNormalMap(), 1.0);
    FragData3 = vec4(vec3(SimpleShadowMap(outPos.xyz, 5e-3)), 1.0);
    FragData4 = outPos;
}

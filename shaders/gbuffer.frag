#version 330 core

uniform sampler2D Kd;
uniform sampler2D Nt;
uniform sampler2D ShadowMap;

out vec4 FragData[5];

in mat4 outLightMVP;

in highp vec2 TextureCoord;
in highp vec3 outNormal;
in highp vec4 outPos;
in highp float outDepth;

float SimpleShadowMap(vec3 posWorld,float bias){
    vec4 posLight = outLightMVP * outPos;
    vec2 shadowCoord = clamp(posLight.xy * 0.5 + 0.5, vec2(0.0), vec2(1.0));
    float depthSM = texture(ShadowMap, shadowCoord).x;
    float depth = (posLight.z * 0.5 + 0.5) * 100.0;
    return step(0.0, depthSM - depth + bias);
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
    FragData[0] = vec4(kd, 1.0);
    FragData[1] = vec4(vec3(outDepth), 1.0);
    FragData[2] = vec4(ApplyTangentNormalMap(), 1.0);
    FragData[3] = vec4(vec3(SimpleShadowMap(outPos.xyz, 5e-3)), 1.0);
    FragData[4] = outPos;
}

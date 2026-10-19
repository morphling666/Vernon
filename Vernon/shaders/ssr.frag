#version 330 core

uniform vec3 uLightDir;
uniform vec3 uCameraPos;
uniform vec3 lightPos;
uniform vec3 intensity;
uniform vec3 uLightRadiance;
uniform int lightType;

uniform sampler2D uGDiffuse;
uniform sampler2D uGDepth;
uniform sampler2D uGNormalWorld;
uniform sampler2D uGShadow;
uniform sampler2D uGPosWorld;

in mat4 worldToScreen;
in vec4 worldPos;
in vec2 texCoord;
out vec4 FragColor;
#define M_PI 3.1415926535897932384626433832795
#define TWO_PI 6.283185307
#define INV_PI 0.31830988618
#define INV_TWO_PI 0.15915494309

float Rand1(inout float p) {
    p = fract(p * .1031);
    p *= p + 33.33;
    p *= p + p;
    return fract(p);
}

vec2 Rand2(inout float p) {
    return vec2(Rand1(p), Rand1(p));
}

float InitRand(vec2 uv) {
    vec3 p3  = fract(vec3(uv.xy, uv.x) * .1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}

vec3 SampleHemisphereUniform(inout float s, out float pdf) {
    vec2 uv = Rand2(s);
    float z = uv.x;
    float phi = uv.y * TWO_PI;
    float sinTheta = sqrt(1.0 - z*z);
    vec3 dir = vec3(sinTheta * cos(phi), sinTheta * sin(phi), z);
    pdf = INV_TWO_PI;
    return dir;
}

vec3 SampleHemisphereCos(inout float s, out float pdf) {
    vec2 uv = Rand2(s);
    float z = sqrt(1.0 - uv.x);
    float phi = uv.y * TWO_PI;
    float sinTheta = sqrt(uv.x);
    vec3 dir = vec3(sinTheta * cos(phi), sinTheta * sin(phi), z);
    pdf = z * INV_PI;
    return dir;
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

vec4 Project(vec4 a) {
    return a / a.w;
}

float GetDepth(vec3 posWorld) {
    float depth = vec4(worldToScreen * vec4(posWorld, 1.0)).w;
    return depth;
}

/*
 * Transform point from world space to screen space([0, 1] x [0, 1])
 *
 */
vec2 GetScreenCoordinate(vec3 posWorld) {
    vec2 uv = Project(worldToScreen * vec4(posWorld, 1.0)).xy * 0.5 + 0.5;
    return uv;
}

float GetGBufferDepth(vec2 uv) {
    float depth = texture(uGDepth, uv).x;
    if (depth < 1e-2) {
        depth = 1000.0;
    }
    return depth;
}

vec3 GetGBufferNormalWorld(vec2 uv) {
    vec3 normal = texture(uGNormalWorld, uv).xyz;
    return normal;
}

vec3 GetGBufferPosWorld(vec2 uv) {
    vec3 posWorld = texture(uGPosWorld, uv).xyz;
    return posWorld;
}

float GetGBufferuShadow(vec2 uv) {
    float visibility = texture(uGShadow, uv).x;
    return visibility;
}

vec3 GetGBufferDiffuse(vec2 uv) {
    // The G-buffer stores linear albedo: the geometry pass samples rgba8_srgb color maps.
    return texture(uGDiffuse, uv).xyz;
}

/*
 * Evaluate diffuse bsdf value.
 *
 * wi, wo are all in world space.
 * uv is in screen space, [0, 1] x [0, 1].
 *
 */
vec3 EvalDiffuse(vec3 wi, vec3 wo, vec2 uv) {
    vec3 outNormal = normalize(GetGBufferNormalWorld(uv));
    float diff = max(dot(wi, outNormal), 0);
    vec3 L = GetGBufferDiffuse(uv);
    return L * diff * INV_PI;
}

#define POINT_LIGHT             0
#define DIRECTIONAL_LIGHT       1
/*
 * Evaluate directional light with shadow map
 * uv is in screen space, [0, 1] x [0, 1].
 *
 */
vec3 EvalDirectionalLight(vec2 uv) {
    vec3 L = vec3(1.0);
    if(lightType == POINT_LIGHT) {
        vec3 light_dir = lightPos - worldPos.xyz;
        float r_square = dot(light_dir, light_dir);
        L = intensity / r_square;
    } else if(lightType == DIRECTIONAL_LIGHT)
        L = uLightRadiance;
    float vis = GetGBufferuShadow(uv);
    return vis * L;
}

bool RayMarch(vec3 ori, vec3 dir, out vec3 hitPos) {
    float march_step = 0.1;
    vec2 uv = vec2(0.5, 0.5);
    int k = 0;
    while(uv.x >= 0 && uv.y >= 0 && uv.x <= 1.0 && uv.y <= 1.0) {
        vec3 march_pos = ori + k * dir;
        vec4 sc = worldToScreen * vec4(march_pos, 1.0);
        sc = sc / sc.w;
        uv = sc.xy * 0.5 + 0.5;
        vec3 pos = GetGBufferPosWorld(uv);
        vec4 sc_p = worldToScreen * vec4(pos, 1.0);
        sc_p = sc_p / sc_p.w;
        if(sc_p.z <= sc.z) {
            hitPos = march_pos;
            return true;
        }
        k += 1;
    }
    return false;
}

#define SAMPLE_NUM 4

void main() {
    float s = InitRand(gl_FragCoord.xy);

    vec3 L = vec3(0.0);
    //L = GetGBufferDiffuse(GetScreenCoordinate(worldPos.xyz));
    vec2 uv = GetScreenCoordinate(worldPos.xyz);
    vec3 wi = vec3(0, 1, 0);
    if(lightType == POINT_LIGHT) {
        wi = normalize(lightPos - worldPos.xyz);
    } else if(lightType == DIRECTIONAL_LIGHT)
        wi = normalize(-uLightDir);
    vec3 wo = normalize(uCameraPos - worldPos.xyz);
    L = EvalDiffuse(wi, wo, uv) * EvalDirectionalLight(uv);
    vec3 g_normal = GetGBufferNormalWorld(uv);
    g_normal = normalize(g_normal);
    vec3 b1,b2;
    LocalBasis(g_normal, b1, b2);
    vec3 L_indir = vec3(0.0);
    for(int i = 0; i < SAMPLE_NUM; ++i) {
        float pdf;
        vec3 dir = SampleHemisphereUniform(s, pdf);
        //vec3 dir = SampleHemisphereCos(s, pdf);
        //dir = dir.x * b1 + dir.y * b2 + dir.z * g_normal;
        dir = normalize(mat3(b1, b2, g_normal) * dir);
        vec3 hit_pos;
        if(RayMarch(worldPos.xyz, dir, hit_pos)) {
            vec2 hit_pos_uv = GetScreenCoordinate(hit_pos);
            L_indir += (EvalDiffuse(dir, wo, uv) / pdf) * EvalDiffuse(wi, dir, hit_pos_uv) *
                       EvalDirectionalLight(hit_pos_uv);
        }
    }
    L_indir /= SAMPLE_NUM;
    L += L_indir;
    vec3 color = pow(clamp(L, vec3(0.0), vec3(1.0)), vec3(1.0 / 2.2));
    FragColor = vec4(vec3(color.rgb), 1.0);
}

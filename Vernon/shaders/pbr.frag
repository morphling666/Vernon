#version 330 core

struct Light {
    vec3 position;      // point light and spot light
    vec3 direction;     // diretional light and spot light
    vec3 intensity;     // point light and spot light
    vec3 radiance;      // diretional light
    float cutoff;       // spot light
    float outer_cutoff; // spot light
    // attenuation param
    float constant;     // point light and spot light
    float linear;       // point light and spot light
    float quadratic;    // point light and spot light
    int type;           // all lights
};

#define MAX_LIGHTS_NUM 4
#define MAX_SHADOW_MAP 4

uniform Light lights[MAX_LIGHTS_NUM]; 

uniform vec3 cameraPos;
uniform int light_num;
// shadow map id
uniform int light_id;
uniform int cascaded_level;

uniform float metallic;
uniform float roughness;
uniform float strength;
uniform float alpha_cutoff;
uniform vec3 emissive_factor;
uniform vec4 base_color_factor;
uniform int double_sided;

in highp vec3 outNormal;
in highp vec3 outPos;
in highp vec2 texCoord;
in highp vec4 ShadowCoord;
out vec4 FragColor;
in vec3 outLa;

uniform sampler2D shadowMap[MAX_SHADOW_MAP];

uniform sampler2D albedoMap;
uniform sampler2D normalMap;
uniform sampler2D metallicRoughnessMap;
uniform sampler2D emissiveMap;
uniform sampler2D occlusionMap;

uniform sampler2D clearcoatMap;
uniform sampler2D clearcoatNormalMap;
uniform float clearcoat_factor;
uniform float clearcoat_roughness;

uniform sampler2D transmissionMap;
uniform float transmission_factor;

uniform sampler2D EmuMap;
uniform sampler2D EavgMap;

#define POINT_LIGHT             0
#define DIRECTIONAL_LIGHT       1
#define SPOT_LIGHT              2

#define NUM_SAMPLES 20
#define BLOCKER_SEARCH_NUM_SAMPLES NUM_SAMPLES
#define PCF_NUM_SAMPLES NUM_SAMPLES
#define NUM_RINGS 10

#define EPS 1e-3
#define PI 3.141592653589793
#define PI2 6.283185307179586
#define INV_PI 0.31830988618
#define LIGHT_WIDTH	0.04

highp float rand_1to1(highp float x ) { 
    // -1 -1
    return fract(sin(x)*10000.0);
}

highp float rand_2to1(vec2 uv ) { 
    // 0 - 1
    const highp float a = 12.9898, b = 78.233, c = 43758.5453;
    highp float dt = dot( uv.xy, vec2( a,b ) ), sn = mod( dt, PI );
    return fract(sin(sn) * c);
}

float unpack(vec4 rgbaDepth) {
    const vec4 bitShift = vec4(1.0, 1.0/256.0, 1.0/(256.0*256.0), 1.0/(256.0*256.0*256.0));
    return dot(rgbaDepth, bitShift);
}

vec2 poissonDisk[NUM_SAMPLES];

void poissonDiskSamples( const in vec2 randomSeed ) {

    float ANGLE_STEP = PI2 * float( NUM_RINGS ) / float( NUM_SAMPLES );
    float INV_NUM_SAMPLES = 1.0 / float( NUM_SAMPLES );

    float angle = rand_2to1( randomSeed ) * PI2;
    float radius = INV_NUM_SAMPLES;
    float radiusStep = radius;

    for( int i = 0; i < NUM_SAMPLES; i ++ ) {
        poissonDisk[i] = vec2( cos( angle ), sin( angle ) ) * pow( radius, 0.75 );
        radius += radiusStep;
        angle += ANGLE_STEP;
    }
}

void uniformDiskSamples( const in vec2 randomSeed ) {

    float randNum = rand_2to1(randomSeed);
    float sampleX = rand_1to1( randNum ) ;
    float sampleY = rand_1to1( sampleX ) ;

    float angle = sampleX * PI2;
    float radius = sqrt(sampleY);

    for( int i = 0; i < NUM_SAMPLES; i ++ ) {
        poissonDisk[i] = vec2( radius * cos(angle) , radius * sin(angle)  );

        sampleX = rand_1to1( sampleY ) ;
        sampleY = rand_1to1( sampleX ) ;

        angle = sampleX * PI2;
        radius = sqrt(sampleY);
    }
}

float simpleShadowMap(vec3 progCoord, vec3 pos_normal) {
    vec3 light_dir =vec3(1.0);
    if (lights[light_id].type == POINT_LIGHT) {
        light_dir = lights[light_id].position - outPos;
    }
    else if (lights[light_id].type == DIRECTIONAL_LIGHT) {
        light_dir = -lights[light_id].direction;
    } else if (lights[light_id].type == SPOT_LIGHT) {
        light_dir = lights[light_id].position - outPos;
    }
    vec3 light_dir_norm = normalize(light_dir);
    // float bias = 0.005;
    float bias = 0.005 * tan(acos(dot(pos_normal, light_dir_norm)));
    bias = clamp(bias, 0, 0.01);
    // float bias = max(0.05 * (1.0 - dot(outNormal, light_dir_norm)), 0.005);
    float visibility = 1.0;
    if(texture(shadowMap[0], progCoord.xy).r < progCoord.z - bias) {
    // if(unpack(texture(shadowMap[0], progCoord.xy)) < progCoord.z - bias) {
        visibility = 0.0;
    }
    return visibility;
}

float findBlocker(vec3 progCoord, vec3 pos_normal) {
    float depth = 0.0;
    int blockers = 0;
    vec3 light_dir =vec3(1.0);
    if (lights[light_id].type == POINT_LIGHT) {
        light_dir = lights[light_id].position - outPos;
    }
    else if (lights[light_id].type == DIRECTIONAL_LIGHT) {
        light_dir = -lights[light_id].direction;
    } else if (lights[light_id].type == SPOT_LIGHT) {
        light_dir = lights[light_id].position - outPos;
    }
    vec3 light_dir_norm = normalize(light_dir);

    float bias = 0.005 * tan(acos(dot(pos_normal, light_dir_norm)));
    bias = clamp(bias, 0, 0.01);
    //float bias = max(0.05 * (1.0 - dot(outNormal, light_dir_norm)), 0.005);

    vec2 texelSize = 1.0 / textureSize(shadowMap[0], 0);
    for(int x = -1; x <= 1; ++x)
    {
        for(int y = -1; y <= 1; ++y)
        {
            // float sampleDepth = unpack(texture(shadowMap[0], progCoord.xy + vec2(x, y) * texelSize));
            float sampleDepth = texture(shadowMap[0], progCoord.xy + vec2(x, y) * texelSize).x;
            if(sampleDepth < progCoord.z - bias) {
                depth += sampleDepth;
                blockers++;
            }
        }
    }
    if(blockers > 0)
        return depth / blockers;
    else
        return -1.0;
}

float PCF(vec3 progCoord, float filter_size, vec3 pos_normal) {
    vec3 light_dir =vec3(1.0);
    if (lights[light_id].type == POINT_LIGHT) {
        light_dir = lights[light_id].position - outPos;
    }
    else if (lights[light_id].type == DIRECTIONAL_LIGHT) {
        light_dir = -lights[light_id].direction;
    } else if (lights[light_id].type == SPOT_LIGHT) {
        light_dir = lights[light_id].position - outPos;
    }
    vec3 light_dir_norm = normalize(light_dir);

    float bias = 0.005 * tan(acos(dot(pos_normal, light_dir_norm)));
    bias = clamp(bias, 0, 0.01);
    //float bias = max(0.05 * (1.0 - dot(outNormal, light_dir_norm)), 0.005);
    //uniformDiskSamples(progCoord.xy);
    poissonDiskSamples(progCoord.xy);
    float curDepth = progCoord.z;
    float shadow = 0.0;
    for(int i = 0; i < NUM_SAMPLES; ++i) {
        //float sampleDepth = unpack(texture(shadowMap[0], progCoord.xy + poissonDisk[i] * filter_size));
        float sampleDepth = texture(shadowMap[0], progCoord.xy + poissonDisk[i] * filter_size).x;
        shadow += curDepth - bias > sampleDepth ? 0.0 : 1.0;
    }
    shadow /= NUM_SAMPLES;
    return shadow;
}

float PCSS(vec3 progCoord, vec3 pos_normal) {
    float avgDepth = findBlocker(progCoord, pos_normal);
    if(avgDepth == -1)
        return 1.0;
    float penumbra = (progCoord.z - avgDepth) * LIGHT_WIDTH / avgDepth;
    return PCF(progCoord, penumbra, pos_normal);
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
    vec3 geomNormal = outNormal;
    if (double_sided != 0 && !gl_FrontFacing)
        geomNormal = -geomNormal;
    vec3 t, b;
    LocalBasis(geomNormal, t, b);
    vec3 nt = texture(normalMap, texCoord).xyz * 2.0 - 1.0;
    nt = normalize(nt.x * t + nt.y * b + nt.z * geomNormal);
    return nt;
}

vec3 calcProgCoord() {
    vec3 progCoord = ShadowCoord.xyz / ShadowCoord.w;
    progCoord = progCoord * 0.5 + 0.5;
    return progCoord;
}

float DistributionGGX(vec3 N, vec3 H, float roughness)
{
   // TODO: To calculate GGX NDF here
    float alpha_2 = pow(roughness, 4);
    float NdotH = max(dot(N, H), 0.0);
    return alpha_2 / (PI * pow(pow(NdotH, 2) * (alpha_2 - 1) + 1, 2));
}

float GeometrySchlickGGX(float NdotV, float roughness)
{
    // TODO: To calculate Smith G1 here
    float k = pow(roughness + 1, 2) / 8.0;
    //float k = roughness * roughness /2.0;
    return NdotV / (NdotV * (1.0 - k) + k);
}

float GeometrySmith(vec3 N, vec3 V, vec3 L, float roughness)
{
    // TODO: To calculate Smith G here
    float NdotV = max(dot(N, V), 0.0);
    float NdotL = max(dot(N, L), 0.0);
    return GeometrySchlickGGX(NdotV, roughness) * GeometrySchlickGGX(NdotL, roughness);
}

vec3 fresnelSchlick(vec3 F0, vec3 V, vec3 H)
{
    // TODO: To calculate Schlick F here
    float VdotH = max(dot(V, H), 0.0);
    return F0 + (vec3(1.0) - F0) * pow(1.0 - VdotH, 5);
}

vec3 AverageFresnel(vec3 r, vec3 g)
{
    return vec3(0.087237) + 0.0230685*g - 0.0864902*g*g + 0.0774594*g*g*g
           + 0.782654*r - 0.136432*r*r + 0.278708*r*r*r
           + 0.19744*g*r + 0.0360605*g*g*r - 0.2586*g*r*r;
}

vec3 MultiScatterBRDF(float NdotL, float NdotV, float r)
{
    // The albedo map is an rgba8_srgb texture, so sampling already returns linear values.
    vec3 albedo = texture(albedoMap, texCoord).rgb * base_color_factor.rgb;

    vec3 E_o = texture(EmuMap, vec2(NdotV, r)).xyz;
    vec3 E_i = texture(EmuMap, vec2(NdotL, r)).xyz;

    vec3 E_avg = texture(EavgMap, vec2(0, r)).xyz;
    vec3 one_minus_Eavg = max(vec3(1.0) - E_avg, vec3(EPS));

    vec3 edgetint = vec3(0.827, 0.792, 0.678);
    vec3 F_avg = AverageFresnel(albedo, edgetint);

    vec3 fms = (vec3(1.0) - E_o) * (vec3(1.0) - E_i) / (PI * one_minus_Eavg);
    vec3 fadd = F_avg * E_avg / (vec3(1.0) - F_avg * one_minus_Eavg);
    return fms * fadd;
}

vec3 calcLightRadiance(Light light, out vec3 L) {
    vec3 light_dir_norm = vec3(0.0);
    vec3 radiance = vec3(0.0);
    if (light.type == POINT_LIGHT) {
        vec3 light_dir = light.position - outPos;
        light_dir_norm = normalize(light_dir);
        float r_square = dot(light_dir, light_dir);
        // attenuation
        float distance = length(light_dir);
        radiance = light.intensity / (light.constant + light.linear * distance + light.quadratic * r_square);
    }
    else if (light.type == DIRECTIONAL_LIGHT) {
        light_dir_norm = normalize(-light.direction);
        radiance = light.radiance;
    } else if (light.type == SPOT_LIGHT) {
        // spotlight (soft edges)
        vec3 light_dir = light.position - outPos;
        light_dir_norm = normalize(light_dir);
        float theta = dot(light_dir_norm, normalize(-light.direction));
        float r_square = dot(light_dir, light_dir);
        float epsilon = (light.cutoff - light.outer_cutoff);
        float factor = clamp((theta - light.outer_cutoff) / epsilon, 0.0, 1.0);
        float distance = length(light_dir);
        radiance = (factor * light.intensity) / (light.constant + light.linear * distance + light.quadratic * r_square);
    }
    L = light_dir_norm;
    return radiance;
}

vec3 getClearcoatNormal() {
    vec3 geomNormal = outNormal;
    if (double_sided != 0 && !gl_FrontFacing)
        geomNormal = -geomNormal;
    vec3 t, b;
    LocalBasis(geomNormal, t, b);
    vec3 nt = texture(clearcoatNormalMap, texCoord).xyz * 2.0 - 1.0;
    return normalize(nt.x * t + nt.y * b + nt.z * geomNormal);
}

vec3 physicalBasedRender(vec3 N, out float out_alpha) {
    vec4 albedo_sample = texture(albedoMap, texCoord);
    vec3 albedo = albedo_sample.rgb * base_color_factor.rgb;
    out_alpha = albedo_sample.a * base_color_factor.a;

    vec4 mr_sample = texture(metallicRoughnessMap, texCoord);
    float actual_roughness = roughness * mr_sample.g;
    float actual_metallic  = metallic  * mr_sample.b;

    vec3 V = normalize(cameraPos - outPos);
    float NdotV = max(dot(N, V), 0.0);

    vec3 F0 = vec3(0.04);
    F0 = mix(F0, albedo, actual_metallic);

    float cc_factor = 0.0;
    float cc_rough = 0.0;
    vec3 Ncc = N;
    if (clearcoat_factor > 0.0) {
        cc_factor = clearcoat_factor * texture(clearcoatMap, texCoord).r;
        cc_rough = clearcoat_roughness;
        Ncc = getClearcoatNormal();
    }

    vec3 Lo = vec3(0.0);
    vec3 L = vec3(0, 0, -1);
    for(int i = 0; i < light_num; i++) {
        vec3 radiance = calcLightRadiance(lights[i], L);
        vec3 H = normalize(V + L);
        float NdotL = max(dot(N, L), 0.0);

        float NDF = DistributionGGX(N, H, actual_roughness);
        float G   = GeometrySmith(N, V, L, actual_roughness);
        vec3 F = fresnelSchlick(F0, V, H);

        vec3 numerator    = NDF * G * F;
        float denominator = max((4.0 * NdotL * NdotV), 0.001);
        vec3 fmicro = numerator / denominator;

        vec3 kD = (vec3(1.0) - F) * (1.0 - actual_metallic);
        vec3 diffuse = kD * albedo * INV_PI;

        vec3 fms = MultiScatterBRDF(NdotL, NdotV, actual_roughness);
        vec3 baseBRDF = diffuse + fmicro + fms;

        if (cc_factor > 0.0) {
            float ccNdotL = max(dot(Ncc, L), 0.0);
            float ccNdotV = max(dot(Ncc, V), 0.0);
            vec3 Fc = fresnelSchlick(vec3(0.04), V, H);
            float Dc = DistributionGGX(Ncc, H, cc_rough);
            float Gc = GeometrySmith(Ncc, V, L, cc_rough);
            float ccDenom = max(4.0 * ccNdotL * ccNdotV, 0.001);
            vec3 ccSpec = Dc * Gc * Fc / ccDenom;
            Lo += (baseBRDF * (1.0 - cc_factor * Fc) * NdotL
                   + ccSpec * cc_factor * ccNdotL) * radiance;
        } else {
            Lo += baseBRDF * radiance * NdotL;
        }
    }

    return Lo;
}

bool inShadowMapRange(vec3 progCoord) {
    return progCoord.x >= 0.0 && progCoord.x <= 1.0 &&
           progCoord.y >= 0.0 && progCoord.y <= 1.0 &&
           progCoord.z >= 0.0 && progCoord.z <= 1.0;
}

void main()
{
    vec3 N = ApplyTangentNormalMap();

    float visibility = 1.0;
    if (cascaded_level > 0) {
        vec3 progCoord = calcProgCoord();
        vec2 texelSize = 1.0 / textureSize(shadowMap[0], 0);
        visibility = PCF(progCoord, texelSize.x, N);
    }

    float alpha = 1.0;
    vec3 radiance = physicalBasedRender(N, alpha);
    if (alpha < alpha_cutoff)
        discard;

    // Occlusion and emission act on linear light; tone mapping and the display encode come last.
    vec3 emissive_color = emissive_factor * texture(emissiveMap, texCoord).rgb;
    float occlusion = mix(1.0, texture(occlusionMap, texCoord).r, strength);
    radiance = occlusion * visibility * radiance + emissive_color;
    vec3 color = pow(radiance / (radiance + vec3(1.0)), vec3(1.0 / 2.2));

    float transmission = transmission_factor * texture(transmissionMap, texCoord).r;
    if (transmission > 0.0) {
        alpha *= (1.0 - transmission);
    }

    FragColor = vec4(color, alpha);
}

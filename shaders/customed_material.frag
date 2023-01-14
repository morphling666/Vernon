#version 330 core

uniform vec3 lightPos;
uniform vec3 lightDir;
uniform vec3 cameraPos;
uniform vec3 intensity;
uniform vec3 lightRadiance;
uniform int lightType;
uniform int material_type;

in highp vec3 outNormal;
in highp vec3 outPos;
in highp vec2 texCoord;
in highp vec4 ShadowCoord;
out vec4 FragColor;
in vec3 outLa;

uniform sampler2D shadowMap;
uniform sampler2D EmuMap;
uniform sampler2D EavgMap;

#define POINT_LIGHT             0
#define DIRECTIONAL_LIGHT       1

#define BLINNPHONG_MATERIAL     1
#define PBR_MATERIAL            2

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

float simpleShadowMap(vec3 progCoord) {
    vec3 light_dir = lightPos - outPos;
    vec3 light_dir_norm = normalize(light_dir);
    //float bias = 0.005;
    float bias = 0.005 * tan(acos(dot(outNormal, light_dir_norm)));
    bias = clamp(bias, 0, 0.01);
    //float bias = max(0.05 * (1.0 - dot(outNormal, light_dir_norm)), 0.005);

    float visibility = 1.0;

    if(unpack(texture(shadowMap, progCoord.xy)) < progCoord.z - bias)
        visibility = 0.5;
    return visibility;
}

float findBlocker(vec3 progCoord) {
    float depth = 0.0;
    int blockers = 0;
    vec3 light_dir = lightPos - outPos;
    vec3 light_dir_norm = normalize(light_dir);

    float bias = 0.005 * tan(acos(dot(outNormal, light_dir_norm)));
    bias = clamp(bias, 0, 0.01);
    //float bias = max(0.05 * (1.0 - dot(outNormal, light_dir_norm)), 0.005);

    vec2 texelSize = 1.0 / textureSize(shadowMap, 0);
    for(int x = -1; x <= 1; ++x)
    {
        for(int y = -1; y <= 1; ++y)
        {
            float sampleDepth = unpack(texture(shadowMap, progCoord.xy + vec2(x, y) * texelSize));
            if(sampleDepth < progCoord.z - bias) {
                depth += sampleDepth;
                blockers++;
            }
        }
    }
    if(blockers > 0)
        return depth / blockers;
    else
        return -1;
}

float PCF(vec3 progCoord, float filter_size) {
    vec3 light_dir = lightPos - outPos;
    vec3 light_dir_norm = normalize(light_dir);

    float bias = 0.005 * tan(acos(dot(outNormal, light_dir_norm)));
    bias = clamp(bias, 0, 0.01);
    //float bias = max(0.05 * (1.0 - dot(outNormal, light_dir_norm)), 0.005);
    //uniformDiskSamples(progCoord.xy);
    poissonDiskSamples(progCoord.xy);
    float curDepth = progCoord.z;
    float shadow = 0.0;
    for(int i = 0; i < NUM_SAMPLES; ++i) {
        float sampleDepth = unpack(texture(shadowMap, progCoord.xy + poissonDisk[i] * filter_size));
        shadow += curDepth - bias > sampleDepth ? 0.5 : 1.0;
    }
    shadow /= NUM_SAMPLES;
    return shadow;
}

float PCSS(vec3 progCoord) {
    float avgDepth = findBlocker(progCoord);
    if(avgDepth == -1)
        return 1.0;
    float penumbra = (progCoord.z - avgDepth) * LIGHT_WIDTH / avgDepth;
    return PCF(progCoord, penumbra);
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

vec3 calcProgCoord() {
    vec3 progCoord = ShadowCoord.xyz / ShadowCoord.w;
    progCoord = progCoord * 0.5 + 0.5;
    return progCoord;
}
vec3 constant_1() {
	return vec3(0.580392, 1.000000, 0.882353);
}

float DistributionGGX(vec3 N, vec3 H, float roughness)
     {
         float alpha_2 = pow(roughness, 4);
         float NdotH = max(dot(N, H), 0.0);
         return alpha_2 / (PI * pow(pow(NdotH, 2) * (alpha_2 - 1) + 1, 2));
     }
     float GeometrySchlickGGX(float NdotV, float roughness)
     {
         float k = pow(roughness + 1, 2) / 8.0;
         return NdotV / (NdotV * (1.0 - k) + k);
     }
     float GeometrySmith(vec3 N, vec3 V, vec3 L, float roughness)
     {
         float NdotV = max(dot(N, V), 0.0);
         float NdotL = max(dot(N, L), 0.0);
         return GeometrySchlickGGX(NdotV, roughness) * GeometrySchlickGGX(NdotL, roughness);
     }
     vec3 fresnelSchlick(vec3 F0, vec3 V, vec3 H)
     {
         float VdotH = max(dot(V, H), 0.0);
         return F0 + (vec3(1.0) - F0) * pow(1.0 - VdotH, 5);
     }
     vec3 AverageFresnel(vec3 r, vec3 g)
     {
         return vec3(0.087237) + 0.0230685*g - 0.0864902*g*g + 0.0774594*g*g*g
                + 0.782654*r - 0.136432*r*r + 0.278708*r*r*r
                + 0.19744*g*r + 0.0360605*g*g*r - 0.2586*g*r*r;
     }
     vec3 MultiScatterBRDF(float NdotL, float NdotV, float roughness, vec3 color)
     {
         vec3 albedo = color;
         vec3 E_o = texture(EmuMap, vec2(NdotV, roughness)).xyz;
         vec3 E_i = texture(EmuMap, vec2(NdotL, roughness)).xyz;
         vec3 E_avg = texture(EavgMap, vec2(0, roughness)).xyz;
         vec3 edgetint = vec3(0.827, 0.792, 0.678);
         vec3 F_avg = AverageFresnel(albedo, edgetint);
         vec3 fms = vec3((vec3(1.0) - E_o) * (vec3(1.0) - E_i) / (PI * (vec3(1.0) - E_avg)));
         vec3 fadd = F_avg * E_avg / (vec3(1.0) - F_avg * (vec3(1.0) - E_avg));
         return fms * fadd;
     }
uniform float PBRMaterial0_strength;
uniform float PBRMaterial0_metallic;
uniform float PBRMaterial0_roughness;
uniform vec3 PBRMaterial0_occlusion_color;
uniform vec3 PBRMaterial0_emissive_factor;
uniform vec4 PBRMaterial0_base_color_factor;
uniform vec3 PBRMaterial0_normal;
uniform vec3 PBRMaterial0_emissive_color;

vec3 physicalBasedRender0(vec3 base_color) {
	vec3 albedo = pow(base_color, vec3(2.2));
	vec3 t, b;
                 LocalBasis(outNormal, t, b);
                 vec3 nt =vec3(0, 0, 1);
                 vec3 N = normalize(nt.x * t + nt.y * b + nt.z * outNormal);
	vec3 V = normalize(cameraPos - outPos);
         float NdotV = max(dot(N, V), 0.0);
         vec3 F0 = vec3(0.04);
F0 = mix(F0, albedo, PBRMaterial0_metallic);
vec3 Lo = vec3(0.0);
         vec3 L = vec3(0, 0 , -1);
         vec3 radiance = vec3(1.0);
         if(lightType == POINT_LIGHT) {
             vec3 light_dir = lightPos - outPos;
             L = normalize(light_dir);
             float r_square = dot(light_dir, light_dir);
             radiance = intensity / r_square;
         }
         else if(lightType == DIRECTIONAL_LIGHT) {
             L = normalize(-lightDir);
             radiance = lightRadiance;
         }
         vec3 H = normalize(V + L);
         float NdotL = max(dot(N, L), 0.0);
float NDF = DistributionGGX(N, H, PBRMaterial0_roughness);
float G = GeometrySmith(N, V, L, PBRMaterial0_roughness);
	vec3 F = fresnelSchlick(F0, V, H);
         vec3 numerator    = NDF * G * F;
         float denominator = max((4.0 * NdotL * NdotV), 0.001);
         vec3 fmicro = numerator / denominator;
	vec3 fms = MultiScatterBRDF(NdotL, NdotV, PBRMaterial0_roughness, albedo);
	vec3 BRDF = fmicro + fms;
         Lo += BRDF * radiance * NdotL;
         vec3 color = Lo;
         color = color / (color + vec3(1.0));
         color = pow(color, vec3(1.0/2.2));
         return color;
     }
vec3 material_func() {
	vec3 ConstantVector31_output_out = constant_1();
	vec3 PBRMaterial0_input_base_color = ConstantVector31_output_out;
	return physicalBasedRender0(PBRMaterial0_input_base_color);
}
void main()
     {
         float visibility = 1.0;
         vec3 progCoord = calcProgCoord();
         vec2 texelSize = 1.0 / textureSize(shadowMap, 0);
         //visibility = simpleShadowMap(progCoord);
         //visibility = PCF(progCoord, texelSize.x);
         //visibility = PCSS(progCoord);
         vec3 color = material_func();
         //vec3 emissive_color = emissive_factor * texture(emissiveMap, texCoord).rgb;
         //float occlusion_color = 1.0 - strength * texture(occlusionMap, texCoord).r;
         //SSAO + Reflective + Emissive
         //color = occlusion_color * (color + emissive_color);
         FragColor = vec4(visibility * color, 1.0);
     }

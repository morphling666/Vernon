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

uniform Light light; 

uniform sampler2D Kd;
uniform sampler2D Nt;
uniform sampler2D ShadowMap;

out vec4 FragData[4];

in vec4 ShadowCoord;

in highp vec2 TextureCoord;
in highp vec3 outNormal;
in highp vec4 outPos;
in highp float outDepth;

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

float simpleShadowMap(vec3 progCoord, vec3 light_dir, vec3 N) {

    float bias = 0.005 * tan(acos(dot(N, light_dir)));
    bias = clamp(bias, 0, 0.01);
    //float bias = max(0.05 * (1.0 - dot(outNormal, light_dir_norm)), 0.005);

    float visibility = 1.0;

    if(texture(ShadowMap, progCoord.xy).x < progCoord.z - bias)
        visibility = 0.0;
    return visibility;
}

float findBlocker(vec3 progCoord, vec3 light_dir, vec3 N) {
    float depth = 0.0;
    int blockers = 0;

    float bias = 0.005 * tan(acos(dot(N, light_dir)));
    bias = clamp(bias, 0, 0.01);
    //float bias = max(0.05 * (1.0 - dot(outNormal, light_dir_norm)), 0.005);

    vec2 texelSize = 1.0 / textureSize(ShadowMap, 0);
    for(int x = -1; x <= 1; ++x)
    {
        for(int y = -1; y <= 1; ++y)
        {
            float sampleDepth = texture(ShadowMap, progCoord.xy + vec2(x, y) * texelSize).x;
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

float PCF(vec3 progCoord, float filter_size, vec3 light_dir, vec3 N) {
    float bias = 0.005 * tan(acos(dot(N, light_dir)));
    bias = clamp(bias, 0, 0.01);
    //float bias = max(0.05 * (1.0 - dot(outNormal, light_dir_norm)), 0.005);
    //uniformDiskSamples(progCoord.xy);
    poissonDiskSamples(progCoord.xy);
    float curDepth = progCoord.z;
    float shadow = 0.0;
    for(int i = 0; i < NUM_SAMPLES; ++i) {
        float sampleDepth = texture(ShadowMap, progCoord.xy + poissonDisk[i] * filter_size).x;
        shadow += curDepth - bias > sampleDepth ? 0.0 : 1.0;
    }
    shadow /= NUM_SAMPLES;
    return shadow;
}

float PCSS(vec3 progCoord, vec3 light_dir, vec3 N) {
    float avgDepth = findBlocker(progCoord, light_dir, N);
    if(avgDepth == -1)
        return 1.0;
    float penumbra = (progCoord.z - avgDepth) * LIGHT_WIDTH / avgDepth;
    return PCF(progCoord, penumbra, light_dir, N);
}

vec3 calcProgCoord() {
    vec3 progCoord = ShadowCoord.xyz / ShadowCoord.w;
    progCoord = progCoord * 0.5 + 0.5;
    return progCoord;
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
    float visibility = 1.0;
    vec3 progCoord = calcProgCoord();
    vec2 texelSize = 1.0 / textureSize(ShadowMap, 0);
    vec3 light_dir = vec3(0 , 0, -1);
    if(light.type == POINT_LIGHT) {
        light_dir = normalize(light.position - outPos.xyz);
    }
    else if(light.type == DIRECTIONAL_LIGHT) {
        light_dir = normalize(-light.direction);
    } else if(light.type == SPOT_LIGHT) {
        light_dir = normalize(light.position - outPos.xyz);
    }
    vec3 N = ApplyTangentNormalMap();
    //visibility = simpleShadowMap(progCoord, light_dir, N);
    //visibility = PCF(progCoord, texelSize.x, light_dir, N);
    visibility = PCSS(progCoord, light_dir, N);

    FragData[0] = vec4(kd, 1.0);
    FragData[1] = vec4(N, 1.0);
    FragData[2] = vec4(vec3(visibility), 1.0);
    FragData[3] = outPos;
    // FragData[4] = vec4(vec3(outDepth), 1.0);
    // check whether fragment output is higher than threshold, if so output as brightness color
    // float brightness = dot(kd, vec3(0.2126, 0.7152, 0.0722));
    // if(brightness > 1.0)
    //     FragData[5] = vec4(kd, 1.0);
    // else
    //     FragData[5] = vec4(0.0, 0.0, 0.0, 1.0);
}
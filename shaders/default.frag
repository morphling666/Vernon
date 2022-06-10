#version 330 core

uniform vec3 ka;
uniform vec3 kd;
uniform vec3 ks;
uniform vec3 lightPos;
uniform vec3 cameraPos;
uniform vec3 intensity;
uniform int textureSample;
uniform int normalSample;

in highp vec3 outNormal;
in highp vec3 outPos;
in highp vec2 texCoord;
in highp vec4 ShadowCoord;
out vec4 FragColor;
in vec3 outLa;

uniform sampler2D sampler;
uniform sampler2D shadowMap;
uniform sampler2D normalMap;
#define NUM_SAMPLES 20
#define BLOCKER_SEARCH_NUM_SAMPLES NUM_SAMPLES
#define PCF_NUM_SAMPLES NUM_SAMPLES
#define NUM_RINGS 10

#define EPS 1e-3
#define PI 3.141592653589793
#define PI2 6.283185307179586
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
    //float bias = 0.001;
    float bias = max(0.05 * (1.0 - dot(outNormal, light_dir_norm)), 0.005);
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
    //float bias = 0.003;
    float bias = max(0.05 * (1.0 - dot(outNormal, light_dir_norm)), 0.005);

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
    //float bias = 0.003;
    float bias = max(0.05 * (1.0 - dot(outNormal, light_dir_norm)), 0.005);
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

vec3 blinnPhong() {
    vec3 light_dir = lightPos - outPos;
    //vec3 light_dir = vec3(0.39048811, -0.89896828, 0.19843153);
    vec3 light_dir_norm = normalize(light_dir);

    vec3 color;
    if(textureSample == 1) {
        color = pow(texture(sampler, texCoord).rgb, vec3(2.2));
    } else
        color = kd;
    vec3 pos_normal;
    if(normalSample == 1) {
        pos_normal = normalize(texture(normalMap, texCoord).rgb);
    } else {
        pos_normal = outNormal;
        //pos_normal = texture(normalMap, texCoord).rgb;
    }
    float r_square = dot(light_dir, light_dir);
    float diff = max(dot(light_dir_norm, pos_normal), 0);
    vec3 Ld = color * intensity/r_square * diff;
    vec3 view_norm = normalize(cameraPos - outPos);
    vec3 middle = normalize(view_norm + light_dir_norm);
    vec3 La = 0.05 * ka * color;
    //vec3 La = outLa;
    vec3 Ls = ks * intensity/r_square * pow(max(dot(middle, pos_normal), 0), 32.0);
    vec3 res_color = pow((Ld + Ls + La), vec3(1.0 / 2.2));
    //vec3 res_color = pow(clamp(color, vec3(0.0), vec3(1.0)), vec3(1.0 / 2.2));
    //vec3 res_color = La;
    return res_color;
}

vec3 calcProgCoord() {
    vec3 progCoord = ShadowCoord.xyz / ShadowCoord.w;
    progCoord = progCoord * 0.5 + 0.5;
    return progCoord;
}

void main()
{
    float visibility = 1.0;
    vec3 progCoord = calcProgCoord();
    vec2 texelSize = 1.0 / textureSize(shadowMap, 0);
    //visibility = simpleShadowMap(progCoord);
    //visibility = PCF(progCoord, texelSize.x);
    visibility = PCSS(progCoord);
    vec3 blinnPhongColor = blinnPhong();
    FragColor = vec4(visibility * blinnPhongColor, 1.0);
    /*float vis = 1.0f;
    if(unpack(texture(shadowMap, progCoord.xy)) < progCoord.z - bias)
        vis = 0.5;
    float depthValue = unpack(texture(shadowMap, progCoord.xy));
    FragColor = vis * vec4(vec3(depthValue), 1.0);*/
}

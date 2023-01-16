#version 330 core

uniform vec3 cameraPos;

uniform vec3 lightColor;
uniform vec3 lightPos;
uniform vec3 lightDir;
uniform vec3 intensity;
uniform vec3 lightRadiance;
uniform int lightType;
uniform float constant;
uniform float linear;
uniform float quadratic;
uniform float cutoff;
uniform float outer_cutoff;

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
#define SPOT_LIGHT              2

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
    vec3 light_dir =vec3(1.0);
    if (lightType == POINT_LIGHT) {
        light_dir = lightPos - outPos;
    }
    else if (lightType == DIRECTIONAL_LIGHT) {
        light_dir = -lightDir;
    } else if (lightType == SPOT_LIGHT) {
        light_dir = lightPos - outPos;
    }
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
    vec3 light_dir =vec3(1.0);
    if (lightType == POINT_LIGHT) {
        light_dir = lightPos - outPos;
    }
    else if (lightType == DIRECTIONAL_LIGHT) {
        light_dir = -lightDir;
    } else if (lightType == SPOT_LIGHT) {
        light_dir = lightPos - outPos;
    }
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
    vec3 light_dir =vec3(1.0);
    if (lightType == POINT_LIGHT) {
        light_dir = lightPos - outPos;
    }
    else if (lightType == DIRECTIONAL_LIGHT) {
        light_dir = -lightDir;
    } else if (lightType == SPOT_LIGHT) {
        light_dir = lightPos - outPos;
    }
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
uniform float time_ms;



uniform sampler2D TextureSampler0_Sampler;

uniform vec3 BlinnPhongMaterial1_emissive_factor;
uniform int BlinnPhongMaterial1_illum;
uniform float BlinnPhongMaterial1_shininess;
uniform float BlinnPhongMaterial1_Ni;
uniform vec3 BlinnPhongMaterial1_emissive_color;
uniform float BlinnPhongMaterial1_strength;
uniform float BlinnPhongMaterial1_d;
uniform vec3 BlinnPhongMaterial1_specular_color;
uniform vec3 BlinnPhongMaterial1_occlusion_color;
uniform vec3 BlinnPhongMaterial1_ambient_color;
uniform vec4 BlinnPhongMaterial1_base_color_factor;
uniform vec3 BlinnPhongMaterial1_normal;

vec3 blinnPhong1(vec3 diffuse_color) {
         vec3 light_dir_norm = vec3(0, 0, -1);
         vec3 radiance = vec3(1.0);
         if(lightType == POINT_LIGHT) {
             vec3 light_dir = lightPos - outPos;
             light_dir_norm = normalize(light_dir);
             float r_square = dot(light_dir, light_dir);
             float distance = length(light_dir);
             radiance = intensity / (constant + linear * distance + quadratic * r_square);
         }
         else if(lightType == DIRECTIONAL_LIGHT) {
             light_dir_norm = -normalize(lightDir);
             radiance = lightRadiance;
         }
         else if (lightType == SPOT_LIGHT) {
             // spotlight (soft edges)
             vec3 light_dir = lightPos - outPos;
             light_dir_norm = normalize(light_dir);
             float theta = dot(light_dir_norm, normalize(-lightDir));
             float r_square = dot(light_dir, light_dir);
             float epsilon = (cutoff - outer_cutoff);
             float intens = clamp((theta - outer_cutoff) / epsilon, 0.0, 1.0);
             float distance = length(light_dir);
             radiance = (intens * intensity) / (constant + linear * distance + quadratic * r_square);
         }
	vec3 kd = diffuse_color;
	vec3 t, b;
                 LocalBasis(outNormal, t, b);
                 vec3 nt = vec3(0, 0, 1);
                 vec3 pos_normal = normalize(nt.x * t + nt.y * b + nt.z * outNormal);
	float diff = max(dot(light_dir_norm, pos_normal), 0);
	vec3 Ld = kd * radiance * diff;
         vec3 view_norm = normalize(cameraPos - outPos);
         vec3 middle = normalize(view_norm + light_dir_norm);
         vec3 La = outLa;
	La = 0.05 * BlinnPhongMaterial1_ambient_color * kd;
	float specular = pow(max(dot(middle, pos_normal), 0), BlinnPhongMaterial1_shininess);
	vec3 Ls = BlinnPhongMaterial1_specular_color * radiance * specular;
	vec3 res_color = Ld + Ls + La;
         res_color = pow((res_color) / (res_color + vec3(1.0)), vec3(1.0 / 2.2));
         return res_color;
}

vec3 material_func() {
	float GlobalTime2_output_out = time_ms;
	vec2 TextureCoord5_output_out = texCoord;
	float Add3_input_B = GlobalTime2_output_out;
	float Add3_input_A = GlobalTime2_output_out;
	float Add3_output_out = Add3_input_A + Add3_input_B;
	float Add4_input_B = TextureCoord5_output_out;
	float Add4_input_A = Add3_output_out;
	float Add4_output_out = Add4_input_A + Add4_input_B;
	vec2 TextureSampler0_input_UVs = Add4_output_out;
	vec3 TextureSampler0_output_RGBA = texture(TextureSampler0_Sampler, TextureSampler0_input_UVs).rgb;
	vec3 BlinnPhongMaterial1_input_diffuse_color = TextureSampler0_output_RGBA;
	return blinnPhong1(BlinnPhongMaterial1_input_diffuse_color);
}
void main()
     {
         float visibility = 1.0;
         vec3 progCoord = calcProgCoord();
         vec2 texelSize = 1.0 / textureSize(shadowMap, 0);
         //visibility = simpleShadowMap(progCoord);
         //visibility = PCF(progCoord, texelSize.x);
         visibility = PCSS(progCoord);
         vec3 color = material_func();
         //vec3 emissive_color = emissive_factor * texture(emissiveMap, texCoord).rgb;
         //float occlusion_color = 1.0 - strength * texture(occlusionMap, texCoord).r;
         //SSAO + Reflective + Emissive
         //color = occlusion_color * (color + emissive_color);
         FragColor = vec4(visibility * color, 1.0);
     }

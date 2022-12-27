#include "material_node.h"

namespace Vernon {

CLASS_REGISTER(BlinnPhongMaterialNode)
CLASS_REGISTER(PBRMaterialNode)
CLASS_REGISTER(ConstantNode)
CLASS_REGISTER(ConstantVector2Node)
CLASS_REGISTER(ConstantVector3Node)
CLASS_REGISTER(ConstantVector4Node)
CLASS_REGISTER(AddNode<float>)

std::string &BlinnPhongMaterialNode::codeGenerate() {
    function_code = "vec3 blinnPhong() {\n \
        vec3 light_dir_norm = vec3(0, 0, -1);\n \
        vec3 radiance = vec3(1.0);\n \
        if(lightType == POINT_LIGHT) {\n \
            vec3 light_dir = lightPos - outPos;\n \
            light_dir_norm = normalize(light_dir);\n \
            float r_square = dot(light_dir, light_dir);\n \
            radiance = intensity / r_square;\n \
        }\n \
        else if(lightType == DIRECTIONAL_LIGHT) {\n \
            light_dir_norm = -normalize(lightDir);\n \
            radiance = lightRadiance;\n \
        }\n \
        vec3 color = kd;\n \
        color = pow(texture(albedoMap, texCoord).rgb, vec3(2.2));\n \
        vec3 pos_normal = ApplyTangentNormalMap();\n \
        float diff = max(dot(light_dir_norm, pos_normal), 0);\n \
        vec3 Ld = color * radiance * diff;\n \
        vec3 view_norm = normalize(cameraPos - outPos);\n \
        vec3 middle = normalize(view_norm + light_dir_norm);\n \
        vec3 La = outLa;\n \
        La = 0.05 * ka * color;\n \
        vec3 Ls = ks * radiance * pow(max(dot(middle, pos_normal), 0), 32.0);\n \
        vec3 res_color = pow((Ld + Ls + La), vec3(1.0 / 2.2));\n \
        return res_color;\n \
    }\n";
    return function_code;
}

std::string &PBRMaterialNode::codeGenerate() {
    function_code ="float DistributionGGX(vec3 N, vec3 H, float roughness)\n \
    {\n \
        float alpha_2 = pow(roughness, 4);\n \
        float NdotH = max(dot(N, H), 0.0);\n \
        return alpha_2 / (PI * pow(pow(NdotH, 2) * (alpha_2 - 1) + 1, 2));\n \
    }\n \
    float GeometrySchlickGGX(float NdotV, float roughness)\n \
    {\n \
        float k = pow(roughness + 1, 2) / 8.0;\n \
        return NdotV / (NdotV * (1.0 - k) + k);\n \
    }\n \
    float GeometrySmith(vec3 N, vec3 V, vec3 L, float roughness)\n \
    {\n \
        float NdotV = max(dot(N, V), 0.0);\n \
        float NdotL = max(dot(N, L), 0.0);\n \
        return GeometrySchlickGGX(NdotV, roughness) * GeometrySchlickGGX(NdotL, roughness);\n \
    }\n \
    vec3 fresnelSchlick(vec3 F0, vec3 V, vec3 H)\n \
    {\n \
        float VdotH = max(dot(V, H), 0.0);\n \
        return F0 + (vec3(1.0) - F0) * pow(1.0 - VdotH, 5);\n \
    }\n \
    vec3 AverageFresnel(vec3 r, vec3 g)\n \
    {\n \
        return vec3(0.087237) + 0.0230685*g - 0.0864902*g*g + 0.0774594*g*g*g\n \
               + 0.782654*r - 0.136432*r*r + 0.278708*r*r*r\n \
               + 0.19744*g*r + 0.0360605*g*g*r - 0.2586*g*r*r;\n \
    }\n \
    vec3 MultiScatterBRDF(float NdotL, float NdotV)\n \
    {\n \
        vec3 albedo = pow(texture(albedoMap, texCoord).rgb, vec3(2.2));\n \
        vec3 E_o = texture(EmuMap, vec2(NdotV, roughness)).xyz;\n \
        vec3 E_i = texture(EmuMap, vec2(NdotL, roughness)).xyz;\n \
        vec3 E_avg = texture(EavgMap, vec2(0, roughness)).xyz;\n \
        vec3 edgetint = vec3(0.827, 0.792, 0.678);\n \
        vec3 F_avg = AverageFresnel(albedo, edgetint);\n \
        vec3 fms = vec3((vec3(1.0) - E_o) * (vec3(1.0) - E_i) / (PI * (vec3(1.0) - E_avg)));\n \
        vec3 fadd = F_avg * E_avg / (vec3(1.0) - F_avg * (vec3(1.0) - E_avg));\n \
        return fms * fadd;\n \
    }\n \
    vec3 physicalBasedRender(void) {\n \
        vec3 albedo = pow(texture(albedoMap, texCoord).rgb, vec3(2.2));\n \
        vec3 N = ApplyTangentNormalMap();\n \
        vec3 V = normalize(cameraPos - outPos);\n \
        float NdotV = max(dot(N, V), 0.0);\n \
        vec3 F0 = vec3(0.04);\n \
        F0 = mix(F0, albedo, metallic);\n \
        vec3 Lo = vec3(0.0);\n \
        vec3 L = vec3(0, 0 , -1);\n \
        vec3 radiance = vec3(1.0);\n \
        if(lightType == POINT_LIGHT) {\n \
            vec3 light_dir = lightPos - outPos;\n \
            L = normalize(light_dir);\n \
            float r_square = dot(light_dir, light_dir);\n \
            radiance = intensity / r_square;\n \
        }\n \
        else if(lightType == DIRECTIONAL_LIGHT) {\n \
            L = normalize(-lightDir);\n \
            radiance = lightRadiance;\n \
        }\n \
        vec3 H = normalize(V + L);\n \
        float NdotL = max(dot(N, L), 0.0);\n \
        float NDF = DistributionGGX(N, H, roughness);\n \
        float G   = GeometrySmith(N, V, L, roughness);\n \
        vec3 F = fresnelSchlick(F0, V, H);\n \
        vec3 numerator    = NDF * G * F;\n \
        float denominator = max((4.0 * NdotL * NdotV), 0.001);\n \
        vec3 fmicro = numerator / denominator;\n \
        vec3 fms = MultiScatterBRDF(NdotL, NdotV);\n \
        vec3 BRDF = fmicro + fms;\n \
        Lo += BRDF * radiance * NdotL;\n \
        vec3 color = Lo;\n \
        color = color / (color + vec3(1.0));\n \
        color = pow(color, vec3(1.0/2.2));\n \
        return color;\n \
    }";
    return function_code;
}

}

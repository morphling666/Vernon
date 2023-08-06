#include "material_node.h"

namespace Vernon {

CLASS_REGISTER(BlinnPhongMaterialNode)
CLASS_REGISTER(PBRMaterialNode)
CLASS_REGISTER(ConstantNode)
CLASS_REGISTER(ConstantVector2Node)
CLASS_REGISTER(ConstantVector3Node)
CLASS_REGISTER(ConstantVector4Node)
CLASS_REGISTER(TextureSamplerNode)
CLASS_REGISTER(TextureCoordNode)
CLASS_REGISTER(GlobalTimeNode)
CLASS_REGISTER(AddNode)
CLASS_REGISTER(MultNode)

std::string &MaterialNode::codeGenerate() {
    for (auto &input : node_inputs) {
        if (inputs_connection.find(input.first) != inputs_connection.end()) {
            if (node_inputs[input.first].type() == typeid(float)) {
                param_list[input.first] = std::string("float " + input.first);
            } else if (node_inputs[input.first].type() == typeid(int)) {
                param_list[input.first] = std::string("int " + input.first);
            } else if (node_inputs[input.first].type() == typeid(Eigen::Vector2f)) {
                param_list[input.first] = std::string("vec2 " + input.first);
            } else if (node_inputs[input.first].type() == typeid(Eigen::Vector3f)) {
                param_list[input.first] = std::string("vec3 " + input.first);
            } else if (node_inputs[input.first].type() == typeid(Eigen::Vector4f)) {
                param_list[input.first] = std::string("vec4 " + input.first);
            }
        } else {
            std::string prefix = node_name + std::to_string(node_id) + "_";
            if (node_inputs[input.first].type() == typeid(float)) {
                uniform_param_list[input.first] = std::string("uniform float " + prefix + input.first);
            } else if (node_inputs[input.first].type() == typeid(int)) {
                uniform_param_list[input.first] = std::string("uniform int " + prefix + input.first);
            } else if (node_inputs[input.first].type() == typeid(Render::Sampler2D)) {
                uniform_param_list[input.first] = std::string("uniform sampler2D " + prefix + input.first);
            } else if (node_inputs[input.first].type() == typeid(Eigen::Vector2f)) {
                uniform_param_list[input.first] = std::string("uniform vec2 " + prefix + input.first);
            } else if (node_inputs[input.first].type() == typeid(Eigen::Vector3f)) {
                uniform_param_list[input.first] = std::string("uniform vec3 " + prefix + input.first);
            } else if (node_inputs[input.first].type() == typeid(Eigen::Vector4f)) {
                uniform_param_list[input.first] = std::string("uniform vec4 " + prefix + input.first);
            }
            function_code += uniform_param_list[input.first] + ";\n";
        }
    }
    function_code += "\nvec3 " + function_name + "(";
    int param_size = param_list.size();
    int output_size = node_outputs.size();
    int i = 0;
    for (auto &param : param_list) {
        function_code += param.second;
        if (i != param_size - 1)
            function_code += ", ";
        else if (output_size > 1) {
            function_code += ", ";
            int j = 0;
            for (auto &output : node_outputs) {
                function_code += "out " + typeConvert(output.second.type()) + " " + output.first;
                if (j != output_size - 1)
                    function_code += ", ";
                ++j;
            }
        }
        ++i;
    }
    return function_code;
}

std::string &MaterialNode::codeCaller() {
    int output_size = node_outputs.size();
    int param_size = param_list.size();
    std::string prefix = node_name + std::to_string(node_id);
    if (output_size == 1) {
        // when we have only 1 output, just use something like vec3 var = ...;
        std::string output_name = prefix + "_output_" + node_outputs.begin()->first;
        caller_code += typeConvert(node_outputs.begin()->second.type()) + " " + output_name + " = ";
    } else if (output_size > 1) {
        for (auto &output : node_outputs) {
            // when we have only two or more outputs, the impl is like void func(in vec3 v1, in vec3 var2);
            // caller use format like
            // vec3 var1;
            // vec3 var2;
            // func(var1, var2);
            std::string output_name = prefix + "_output_" + output.first;
            caller_code += typeConvert(output.second.type()) + output_name + ";\n";
        }
    }
    int i = 0;
    caller_code += function_name + "(";
    for (auto &param : param_list) {
        caller_code += prefix + "_input_" + param.first;
        if (i != param_size - 1)
            caller_code += ", ";
        else if (output_size > 2) {
            int j = 0;
            caller_code += ", ";
            for (auto &output : node_outputs) {
                // when we have only two or more outputs, the impl is like void func(in vec3 v1, in vec3 var2);
                // caller use format like
                // vec3 var1;
                // vec3 var2;
                // func(var1, var2);
                std::string output_name = prefix + "_output_" + output.first;
                caller_code += output_name;
                if (j != output_size - 1)
                    caller_code += ", ";
                ++j;
            }
        }
        ++i;
    }
    caller_code += ");\n";
    return caller_code;
}

std::string &BlinnPhongMaterialNode::codeGenerate() {
    MaterialNode::codeGenerate();
    std::string prefix = node_name + std::to_string(node_id) + "_";
    function_code += ") {\n \
        vec3 light_dir_norm = vec3(0, 0, -1);\n \
        vec3 radiance = vec3(1.0);\n \
        if(lightType == POINT_LIGHT) {\n \
            vec3 light_dir = lightPos - outPos;\n \
            light_dir_norm = normalize(light_dir);\n \
            float r_square = dot(light_dir, light_dir);\n \
            float distance = length(light_dir);\n \
            radiance = intensity / (constant + linear * distance + quadratic * r_square);\n \
        }\n \
        else if(lightType == DIRECTIONAL_LIGHT) {\n \
            light_dir_norm = -normalize(lightDir);\n \
            radiance = lightRadiance;\n \
        }\n \
        else if (lightType == SPOT_LIGHT) {\n \
            // spotlight (soft edges)\n \
            vec3 light_dir = lightPos - outPos;\n \
            light_dir_norm = normalize(light_dir);\n \
            float theta = dot(light_dir_norm, normalize(-lightDir));\n \
            float r_square = dot(light_dir, light_dir);\n \
            float epsilon = (cutoff - outer_cutoff);\n \
            float intens = clamp((theta - outer_cutoff) / epsilon, 0.0, 1.0);\n \
            float distance = length(light_dir);\n \
            radiance = (intens * intensity) / (constant + linear * distance + quadratic * r_square);\n \
        }\n";
    if (param_list.find("diffuse_color") != param_list.end()) {
        function_code += "\tvec3 kd = diffuse_color;\n";
    } else
        function_code += expr["diffuse_color"];
    if (param_list.find("normal") != param_list.end()) {
        function_code += "\tvec3 t, b;\n \
            LocalBasis(outNormal, t, b);\n \
            vec3 nt = normal * 2.0 - 1.0;\n \
            vec3 pos_normal = normalize(nt.x * t + nt.y * b + nt.z * outNormal);\n";
    } else
        function_code += expr["normal"];
    function_code += "\tfloat diff = max(dot(light_dir_norm, pos_normal), 0);\n";
    function_code += "\tvec3 Ld = kd * radiance * diff;\n \
        vec3 view_norm = normalize(cameraPos - outPos);\n \
        vec3 middle = normalize(view_norm + light_dir_norm);\n \
        vec3 La = outLa;\n";
    if (param_list.find("ambient_color") != param_list.end()) {
        function_code += "\tLa = 0.05 * ambient_color * kd;\n";
    } else
        function_code += "\tLa = 0.05 * " + prefix + "ambient_color * kd;\n";
    if (param_list.find("shininess") != param_list.end()) {
        function_code += "\tfloat specular = pow(max(dot(middle, pos_normal), 0), shininess);\n";
    } else
        function_code += "\tfloat specular = pow(max(dot(middle, pos_normal), 0), " + prefix + "shininess);\n";
    if (param_list.find("specular_color") != param_list.end()) {
        function_code += "\tvec3 Ls = specular_color * radiance * specular;\n";
    } else
        function_code += "\tvec3 Ls = " + prefix + "specular_color * radiance * specular;\n";
    function_code += "\tvec3 res_color = Ld + Ls + La;\n \
        res_color = pow((res_color) / (res_color + vec3(1.0)), vec3(1.0 / 2.2));\n \
        return res_color;\n}\n";

    return function_code;
}

std::string &PBRMaterialNode::codeGenerate() {
    function_code = "float DistributionGGX(vec3 N, vec3 H, float roughness)\n \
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
    vec3 MultiScatterBRDF(float NdotL, float NdotV, float roughness, vec3 color)\n \
    {\n \
        vec3 albedo = color;\n \
        vec3 E_o = texture(EmuMap, vec2(NdotV, roughness)).xyz;\n \
        vec3 E_i = texture(EmuMap, vec2(NdotL, roughness)).xyz;\n \
        vec3 E_avg = texture(EavgMap, vec2(0, roughness)).xyz;\n \
        vec3 edgetint = vec3(0.827, 0.792, 0.678);\n \
        vec3 F_avg = AverageFresnel(albedo, edgetint);\n \
        vec3 fms = vec3((vec3(1.0) - E_o) * (vec3(1.0) - E_i) / (PI * (vec3(1.0) - E_avg)));\n \
        vec3 fadd = F_avg * E_avg / (vec3(1.0) - F_avg * (vec3(1.0) - E_avg));\n \
        return fms * fadd;\n \
    }\n";
    MaterialNode::codeGenerate();
    function_code += ") {\n";
    if (param_list.find("base_color") != param_list.end()) {
        function_code += "\tvec3 albedo = pow(base_color, vec3(2.2));\n";
    } else
        function_code += expr["base_color"];
    if (param_list.find("normal") != param_list.end()) {
        function_code += "\tvec3 t, b;\n \
            LocalBasis(outNormal, t, b);\n \
            vec3 nt = normal * 2.0 - 1.0;\n \
            vec3 N = normalize(nt.x * t + nt.y * b + nt.z * outNormal);\n";
    } else
        function_code += expr["normal"];
    function_code += "\tvec3 V = normalize(cameraPos - outPos);\n \
        float NdotV = max(dot(N, V), 0.0);\n \
        vec3 F0 = vec3(0.04);\n";
    if (param_list.find("metallic") != param_list.end()) {
        function_code += "\tF0 = mix(F0, albedo, metallic);\n";
    } else
        function_code += expr["metallic"];
    function_code += "\tvec3 Lo = vec3(0.0);\n \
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
        float NdotL = max(dot(N, L), 0.0);\n";
    if (param_list.find("roughness") != param_list.end()) {
        function_code += "\tfloat NDF = DistributionGGX(N, H, roughness);\n \
            float G = GeometrySmith(N, V, L, roughness);\n";
    } else
        function_code += expr["roughness"];

    function_code += "\tvec3 F = fresnelSchlick(F0, V, H);\n \
        vec3 numerator    = NDF * G * F;\n \
        float denominator = max((4.0 * NdotL * NdotV), 0.001);\n \
        vec3 fmicro = numerator / denominator;\n";
    if (param_list.find("roughness") != param_list.end()) {
        function_code += "\tvec3 fms = MultiScatterBRDF(NdotL, NdotV, roughness, albedo);\n";
    } else {
        std::string default_roughness = node_name + std::to_string(node_id) + "_roughness";
        function_code += "\tvec3 fms = MultiScatterBRDF(NdotL, NdotV, " + default_roughness + ", albedo);\n";
    }
    function_code += "\tvec3 BRDF = fmicro + fms;\n \
        Lo += BRDF * radiance * NdotL;\n \
        vec3 color = Lo;\n \
        color = color / (color + vec3(1.0));\n \
        color = pow(color, vec3(1.0/2.2));\n \
        return color;\n \
    }";
    return function_code;
}

} // namespace Vernon

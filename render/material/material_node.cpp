#include "material_node.h"

namespace Vernon {

CLASS_REGISTER(MaterialNode)
CLASS_REGISTER(ConstantNode<float>)
CLASS_REGISTER(AddNode<float>)

std::string &MaterialNode::codeGenerate() {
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

}

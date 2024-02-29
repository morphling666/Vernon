#include "material.h"
#include "env.h"
#include "logger/logger.h"
#include <fstream>

namespace Vernon {

CLASS_REGISTER(Render::BlinnPhongMaterial)
CLASS_REGISTER(Render::PBRMaterial)

namespace Render {

MicrofacetBRDF::MicrofacetBRDF() {
    F0 = Eigen::Vector3f(0.04, 0.04, 0.04);
    NDF = NULL;
}

MicrofacetBRDF::MicrofacetBRDF(double rough, double metal, NormalDistributionFunction *f) {
    F0 = Eigen::Vector3f(0.04, 0.04, 0.04);
    metallic = metal;
    // F0 = mix(F0, albedo, metallic);
    roughness = rough;
    NDF = f;
}

Eigen::Vector3f MicrofacetBRDF::computeBRDF(Eigen::Vector3f &incident, Eigen::Vector3f &outgoing,
                                            Eigen::Vector3f &normal) {
    Eigen::Vector3f n = normal.normalized();
    Eigen::Vector3f light_dir = incident.normalized();
    Eigen::Vector3f view_dir = outgoing.normalized();
    Eigen::Vector3f h = (light_dir + view_dir).normalized();
    double h_dot_n = std::max(h.dot(n), 0.0f);
    double n_dot_v = std::max(n.dot(view_dir), 0.0f);
    double n_dot_l = std::max(n.dot(light_dir), 0.0f);

    return computeFresnelTerm(h_dot_n) * computeShadowMaskingTerm(n_dot_l, n_dot_v) * computeNormalDistribution(n, h) /
           std::max(4 * n_dot_v * n_dot_l, 0.001);
}

Eigen::Vector3f MicrofacetBRDF::computeFresnelTerm(double h_dot_n) {
    Eigen::Vector3f one(1.0, 1.0, 1.0);
    return F0 + (one - F0) * pow(1.0 - h_dot_n, 5);
}

double MicrofacetBRDF::computeShadowMaskingTerm(double l_dot_n, double v_dot_n) {
    // double k = pow(roughness + 1, 2) / 8;
    double k = pow(roughness, 2) / 2;
    double G_lh = l_dot_n / (l_dot_n * (1.0 - k) + k);
    double G_vh = v_dot_n / (v_dot_n * (1.0 - k) + k);
    return G_lh * G_vh;
}

double MicrofacetBRDF::computeNormalDistribution(Eigen::Vector3f &n, Eigen::Vector3f &h) {
    return NDF->compute(n, h, roughness);
}

Material::Material() {
    type = GENERIC_MATERIAL;
    base_color_factor.setOnes();
    emissive_factor.setZero();
    strength = 1.0;
}

Material::Material(const Material &material) {
    type = material.type;
    base_color_factor = material.base_color_factor;
    emissive_factor = material.emissive_factor;
    strength = material.strength;
    material_name = material.material_name;
    uniform_attrs = material.uniform_attrs;
    diffuseTexture = material.diffuseTexture;
    normalTexture = material.normalTexture;
    emissiveTexture = material.emissiveTexture;
    occlusionTexture = material.occlusionTexture;
}

Material &Material::operator=(const Material &material) {
    type = material.type;
    base_color_factor = material.base_color_factor;
    emissive_factor = material.emissive_factor;
    strength = material.strength;
    material_name = material.material_name;
    uniform_attrs = material.uniform_attrs;
    diffuseTexture = material.diffuseTexture;
    normalTexture = material.normalTexture;
    emissiveTexture = material.emissiveTexture;
    occlusionTexture = material.occlusionTexture;
    return *this;
}

void Material::setShader(const std::string &mat_shader) {
    std::string main_str = "void main()\n \
    {\n \
        float visibility = 1.0;\n \
        vec3 progCoord = calcProgCoord();\n \
        vec2 texelSize = 1.0 / textureSize(shadowMap, 0);\n \
        //visibility = simpleShadowMap(progCoord);\n \
        //visibility = PCF(progCoord, texelSize.x);\n \
        visibility = PCSS(progCoord);\n \
        vec3 color = material_func();\n \
        //vec3 emissive_color = emissive_factor * texture(emissiveMap, texCoord).rgb;\n \
        //float occlusion_color = 1.0 - strength * texture(occlusionMap, texCoord).r;\n \
        //SSAO + Reflective + Emissive\n \
        //color = occlusion_color * (color + emissive_color);\n \
        FragColor = vec4(visibility * color, 1.0);\n \
    }\n";
    std::string line;
    std::string target_frag = vernon_base_dir + "shaders/" + material_name + ".frag";
    std::fstream template_file("shaders/material_template.frag");
    std::fstream target_file(target_frag, std::ios::out);
    if (!template_file.is_open() || !target_file.is_open()) {
        std::cout << "set shader error" << std::endl;
        return;
    }
    while (getline(template_file, line)) {
        target_file << line + "\n";
    }
    target_file << mat_shader + main_str;
    template_file.close();
    target_file.close();
    shader.shaderInit(vernon_base_dir + "shaders/customed_material.vert",
                      vernon_base_dir + "shaders/customed_material.frag");
    std::string name = vernon_base_dir + "assets/models/pbr/Eu.png";
    // string name = vernon_base_dir + "models/pbr/GGX_E_LUT.png";
    basicEmuTexture.createTexture(name, GL_RGB, GL_UNSIGNED_BYTE);
    name = vernon_base_dir + "assets/models/pbr/Eavg.png";
    // name = vernon_base_dir + "models/pbr/GGX_Eavg_LUT.png";
    basicEavgTexture.createTexture(name, GL_RGB, GL_UNSIGNED_BYTE);
}

void Material::loadUniformData() {
    for (auto &attr : uniform_attrs) {
        // std::cout << "attr name="<<attr.name<<std::endl;
        if (attr.name == "time_ms") {
            float time_ms = VernonTimer::getSceneRunningTime();
            std::cout << "time ms=" << time_ms << std::endl;
            attr.ptr = &time_ms;
            shader.SetUniformLocation(attr.ptr, attr.type, attr.count, attr.name);
        } else if (attr.type == SAMPLER2D) {
            Sampler2D sampler = std::any_cast<Sampler2D>(attr.value);
            sampler.generateSamplerID(shader);
            int sampler_id = sampler.sampler;
            attr.ptr = &sampler_id;
            // std::cout << "sampler id = " << sampler_id << std::endl;
            shader.SetUniformLocation(attr.ptr, attr.type, attr.count, attr.name);
            sampler.texture.bindTexture(GL_TEXTURE0 + sampler_id);
        } else {
            if (attr.type == SCALAR_INT) {
                int val = std::any_cast<int>(attr.value);
                attr.ptr = &val;
                // std::cout << "attr name=" << attr.name << ",value=" <<val<<std::endl;
                shader.SetUniformLocation(attr.ptr, attr.type, attr.count, attr.name);
            } else if (attr.type == SCALAR_FLOAT) {
                float val = std::any_cast<float>(attr.value);
                attr.ptr = &val;
                // std::cout << "attr name=" << attr.name << ",value=" <<val<<std::endl;
                shader.SetUniformLocation(attr.ptr, attr.type, attr.count, attr.name);
            } else if (attr.type == VECTOR2) {
                // attr.ptr = std::any_cast<Eigen::Vector2f>(attr.value).data();
                Eigen::Vector2f val = std::any_cast<Eigen::Vector2f>(attr.value);
                attr.ptr = val.data();
                shader.SetUniformLocation(attr.ptr, attr.type, attr.count, attr.name);
            } else if (attr.type == VECTOR3) {
                // std::cout << "attr name=" << attr.name << ",value="
                // <<std::any_cast<Eigen::Vector3f>(attr.value)<<std::endl; attr.ptr =
                // std::any_cast<Eigen::Vector3f>(attr.value).data();
                Eigen::Vector3f val = std::any_cast<Eigen::Vector3f>(attr.value);
                attr.ptr = val.data();
                shader.SetUniformLocation(attr.ptr, attr.type, attr.count, attr.name);
            } else if (attr.type == VECTOR4) {
                // std::cout << "attr name=" << attr.name << ",value="
                // <<std::any_cast<Eigen::Vector4f>(attr.value)<<std::endl; attr.ptr =
                // std::any_cast<Eigen::Vector4f>(attr.value).data();
                Eigen::Vector4f val = std::any_cast<Eigen::Vector4f>(attr.value);
                attr.ptr = val.data();
                shader.SetUniformLocation(attr.ptr, attr.type, attr.count, attr.name);
            } else if (attr.type == MATRIX3x3) {
                // attr.ptr = std::any_cast<Eigen::Matrix3f>(attr.value).data();
                Eigen::Matrix3f val = std::any_cast<Eigen::Matrix3f>(attr.value);
                attr.ptr = val.data();
                shader.SetUniformLocation(attr.ptr, attr.type, attr.count, attr.name);
            } else if (attr.type == MATRIX4x4) {
                // attr.ptr = std::any_cast<Eigen::Matrix4f>(attr.value).data();
                Eigen::Matrix4f val = std::any_cast<Eigen::Matrix4f>(attr.value);
                attr.ptr = val.data();
                shader.SetUniformLocation(attr.ptr, attr.type, attr.count, attr.name);
            }
        }
    }
    int EmuMap = shader.allocateSamplerID();
    shader.SetUniformLocation(&EmuMap, SAMPLER2D, 1, "EmuMap");
    int EavgMap = shader.allocateSamplerID();
    shader.SetUniformLocation(&EavgMap, SAMPLER2D, 1, "EavgMap");
    basicEmuTexture.bindTexture(GL_TEXTURE0 + EmuMap);
    basicEavgTexture.bindTexture(GL_TEXTURE0 + EavgMap);
}

Material::~Material() {}

BlinnPhongMaterial::BlinnPhongMaterial() {
    type = BLINPHONG_MATERIAL;
    ambient_color = Eigen::Vector3f(0.005, 0.005, 0.005);
    diffuse_color = Eigen::Vector3f(0.5, 0.5, 0.5);
    // specular_color = Eigen::Vector3f(0.7937, 0.7937, 0.7937);
    specular_color = Eigen::Vector3f(0.4, 0.4, 0.4);
    emissive_color.setZero();
    Ni = 1.0;
    shininess = 32.0;
    d = 1.0;
    illum = 1;
    base_color_factor.setOnes();
    emissive_factor.setZero();
    shader.shaderInit(vernon_base_dir + "shaders/blinnphong.vert", vernon_base_dir + "shaders/blinnphong.frag");
    diffuseTexture.createTexture(diffuse_color);
    specularTexture.createTexture(specular_color);
    ambientTexture.createTexture(ambient_color);
    emissiveTexture.createTexture(emissive_color);
    normalTexture.createTexture(Eigen::Vector3f(0.5, 0.5, 1.0));
}

BlinnPhongMaterial::BlinnPhongMaterial(const Eigen::Vector3f &ambient, const Eigen::Vector3f &diffuse,
                                       const Eigen::Vector3f &specular) {
    type = BLINPHONG_MATERIAL;
    ambient_color = ambient;
    diffuse_color = diffuse;
    specular_color = specular;
    emissive_color.setZero();
    Ni = 1.0;
    shininess = 32.0;
    d = 1.0;
    illum = 1;
    base_color_factor.setOnes();
    emissive_factor.setZero();
    shader.shaderInit(vernon_base_dir + "shaders/blinnphong.vert", vernon_base_dir + "shaders/blinnphong.frag");
    diffuseTexture.createTexture(diffuse_color);
    specularTexture.createTexture(specular_color);
    ambientTexture.createTexture(ambient_color);
    emissiveTexture.createTexture(emissive_color);
    normalTexture.createTexture(Eigen::Vector3f(0.5, 0.5, 1.0));
}

BlinnPhongMaterial::BlinnPhongMaterial(const BlinnPhongMaterial &material) {
    type = material.type;
    ambient_color = material.ambient_color;
    diffuse_color = material.diffuse_color;
    specular_color = material.specular_color;
    emissive_color = material.emissive_color;
    Ni = material.Ni;
    shininess = material.shininess;
    d = material.d;
    illum = material.illum;
    map_Kd = material.map_Kd;
    map_Ks = material.map_Ks;
    shader.shaderInit(vernon_base_dir + "shaders/blinnphong.vert", vernon_base_dir + "shaders/blinnphong.frag");
    diffuseTexture = material.diffuseTexture;
    normalTexture = material.normalTexture;
    emissiveTexture = material.emissiveTexture;
    occlusionTexture = material.occlusionTexture;
    specularTexture = material.specularTexture;
    ambientTexture = material.ambientTexture;
}

BlinnPhongMaterial &BlinnPhongMaterial::operator=(const BlinnPhongMaterial &material) {
    type = material.type;
    ambient_color = material.ambient_color;
    diffuse_color = material.diffuse_color;
    specular_color = material.specular_color;
    emissive_color = material.emissive_color;
    Ni = material.Ni;
    shininess = material.shininess;
    d = material.d;
    illum = material.illum;
    map_Kd = material.map_Kd;
    map_Ks = material.map_Ks;
    shader.shaderInit(vernon_base_dir + "shaders/blinnphong.vert", vernon_base_dir + "shaders/blinnphong.frag");
    diffuseTexture = material.diffuseTexture;
    normalTexture = material.normalTexture;
    emissiveTexture = material.emissiveTexture;
    occlusionTexture = material.occlusionTexture;
    specularTexture = material.specularTexture;
    ambientTexture = material.ambientTexture;
    return *this;
}

void BlinnPhongMaterial::setAmbientColor(const Eigen::Vector3f &Ka) {
    ambient_color = Ka;
    ambientTexture.createTexture(Ka);
}

void BlinnPhongMaterial::setDiffuseColor(const Eigen::Vector3f &Kd) {
    diffuse_color = Kd;
    diffuseTexture.createTexture(Kd);
}

void BlinnPhongMaterial::setSpecularColor(const Eigen::Vector3f &Ks) {
    specular_color = Ks;
    specularTexture.createTexture(Ks);
}

void BlinnPhongMaterial::setEmissiveColor(const Eigen::Vector3f &Ke) {
    emissive_color = Ke;
    emissiveTexture.createTexture(Ke);
}

void BlinnPhongMaterial::loadUniformData() {
    int diffuseMap = shader.allocateSamplerID();
    shader.SetUniformLocation(&diffuseMap, SAMPLER2D, 1, "diffuseMap");

    int specularMap = shader.allocateSamplerID();
    shader.SetUniformLocation(&specularMap, SAMPLER2D, 1, "specularMap");

    int ambientMap = shader.allocateSamplerID();
    shader.SetUniformLocation(&ambientMap, SAMPLER2D, 1, "ambientMap");

    int normalMap = shader.allocateSamplerID();
    shader.SetUniformLocation(&normalMap, SAMPLER2D, 1, "normalMap");

    int emissiveMap = shader.allocateSamplerID();
    shader.SetUniformLocation(&emissiveMap, SAMPLER2D, 1, "emissiveMap");
    int occlusionMap = shader.allocateSamplerID();
    shader.SetUniformLocation(&occlusionMap, SAMPLER2D, 1, "occlusionMap");

    // shader.SetUniformLocation(ambient_color.data(), VECTOR3, 1, "ka");
    // shader.SetUniformLocation(diffuse_color.data(), VECTOR3, 1, "kd");
    // shader.SetUniformLocation(specular_color.data(), VECTOR3, 1, "ks");
    shader.SetUniformLocation(&shininess, SCALAR_FLOAT, 1, "shininess");

    shader.SetUniformLocation(&strength, SCALAR_FLOAT, 1, "strength");
    shader.SetUniformLocation(emissive_factor.data(), VECTOR3, 1, "emissive_factor");
    shader.SetUniformLocation(base_color_factor.data(), VECTOR4, 1, "base_color_factor");
    // std::cout << "render material=" << material_name << std::endl;
    // std::cout << "diffuse id=" << diffuseTexture.texture_id << std::endl;
    diffuseTexture.bindTexture(GL_TEXTURE0 + diffuseMap);
    specularTexture.bindTexture(GL_TEXTURE0 + specularMap);
    ambientTexture.bindTexture(GL_TEXTURE0 + ambientMap);
    normalTexture.bindTexture(GL_TEXTURE0 + normalMap);
    emissiveTexture.bindTexture(GL_TEXTURE0 + emissiveMap);
    occlusionTexture.bindTexture(GL_TEXTURE0 + occlusionMap);
}

PBRMaterial::PBRMaterial() {
    type = PBR_MATERIAL;
    roughness = 0.2;
    metallic = 0.9;
    base_color_factor.setOnes();
    emissive_factor.setZero();
    std::string name = vernon_base_dir + "assets/models/pbr/Eu.png";
    EmuTexture.createTexture(name, GL_RGB, GL_UNSIGNED_BYTE);
    name = vernon_base_dir + "assets/models/pbr/Eavg.png";
    EavgTexture.createTexture(name, GL_RGB, GL_UNSIGNED_BYTE);
    shader.shaderInit(vernon_base_dir + "shaders/pbr.vert", vernon_base_dir + "shaders/pbr.frag");
    diffuseTexture.createTexture(Eigen::Vector3f(0.5, 0.5, 0.5));
    normalTexture.createTexture(Eigen::Vector3f(0.5, 0.5, 1.0));
}

PBRMaterial::PBRMaterial(float rough_, float metallic_) {
    type = PBR_MATERIAL;
    roughness = rough_;
    metallic = metallic_;
    base_color_factor.setOnes();
    emissive_factor.setZero();
    std::string name = vernon_base_dir + "assets/models/pbr/Eu.png";
    name = vernon_base_dir + "assets/models/pbr/Eavg.png";
    EavgTexture.createTexture(name, GL_RGB, GL_UNSIGNED_BYTE);
    shader.shaderInit(vernon_base_dir + "shaders/pbr.vert", vernon_base_dir + "shaders/pbr.frag");
    diffuseTexture.createTexture(Eigen::Vector3f(0.5, 0.5, 0.5));
    normalTexture.createTexture(Eigen::Vector3f(0.5, 0.5, 1.0));
}

PBRMaterial::PBRMaterial(const PBRMaterial &material) {
    type = material.type;
    base_color_factor = material.base_color_factor;
    emissive_factor = material.emissive_factor;
    strength = material.strength;
    roughness = material.roughness;
    metallic = material.metallic;
    shader.shaderInit(vernon_base_dir + "shaders/pbr.vert", vernon_base_dir + "shaders/pbr.frag");
    EmuTexture = material.EmuTexture;
    EavgTexture = material.EavgTexture;
    diffuseTexture = material.diffuseTexture;
    normalTexture = material.normalTexture;
    emissiveTexture = material.emissiveTexture;
    occlusionTexture = material.occlusionTexture;
}

PBRMaterial &PBRMaterial::operator=(const PBRMaterial &material) {
    type = material.type;
    base_color_factor = material.base_color_factor;
    emissive_factor = material.emissive_factor;
    strength = material.strength;
    roughness = material.roughness;
    metallic = material.metallic;
    shader.shaderInit(vernon_base_dir + "shaders/pbr.vert", vernon_base_dir + "shaders/pbr.frag");
    EmuTexture = material.EmuTexture;
    EavgTexture = material.EavgTexture;
    diffuseTexture = material.diffuseTexture;
    normalTexture = material.normalTexture;
    emissiveTexture = material.emissiveTexture;
    occlusionTexture = material.occlusionTexture;
    return *this;
}

void PBRMaterial::loadUniformData() {
    int albedoMap = shader.allocateSamplerID();
    shader.SetUniformLocation(&albedoMap, SAMPLER2D, 1, "albedoMap");

    int normalMap = shader.allocateSamplerID();
    shader.SetUniformLocation(&normalMap, SAMPLER2D, 1, "normalMap");

    int emissiveMap = shader.allocateSamplerID();
    shader.SetUniformLocation(&emissiveMap, SAMPLER2D, 1, "emissiveMap");
    int occlusionMap = shader.allocateSamplerID();
    shader.SetUniformLocation(&occlusionMap, SAMPLER2D, 1, "occlusionMap");
    int EmuMap = shader.allocateSamplerID();
    shader.SetUniformLocation(&EmuMap, SAMPLER2D, 1, "EmuMap");
    int EavgMap = shader.allocateSamplerID();
    shader.SetUniformLocation(&EavgMap, SAMPLER2D, 1, "EavgMap");
    shader.SetUniformLocation(&metallic, SCALAR_FLOAT, 1, "metallic");
    shader.SetUniformLocation(&roughness, SCALAR_FLOAT, 1, "roughness");

    diffuseTexture.bindTexture(GL_TEXTURE0 + albedoMap);
    normalTexture.bindTexture(GL_TEXTURE0 + normalMap);
    emissiveTexture.bindTexture(GL_TEXTURE0 + emissiveMap);
    occlusionTexture.bindTexture(GL_TEXTURE0 + occlusionMap);

    EmuTexture.bindTexture(GL_TEXTURE0 + EmuMap);
    EavgTexture.bindTexture(GL_TEXTURE0 + EavgMap);
}

void MaterialLibrary::registerMaterial(const std::string &name, const std::shared_ptr<Material> &material) {
    material_library[name] = material;
}

void MaterialLibrary::printMaterials() {
    for (auto it = material_library.begin(); it != material_library.end(); ++it) {
        VLogging.getLogger("MaterialLib").VDebug("material name: {}, material type: {}", it->first, it->second->type);
    }
}

std::shared_ptr<Material> MaterialLibrary::getMaterial(const std::string &name) {
    if (material_library.find(name) != material_library.end()) {
        std::shared_ptr<Material> &material = material_library[name];
        if (material->type == GENERIC_MATERIAL) {
            return std::make_shared<Material>(*material);
        } else if (material->type == BLINPHONG_MATERIAL) {
            return std::make_shared<BlinnPhongMaterial>(*(std::dynamic_pointer_cast<BlinnPhongMaterial>(material)));
        } else if (material->type == PBR_MATERIAL) {
            return std::make_shared<PBRMaterial>(*(std::dynamic_pointer_cast<PBRMaterial>(material)));
        }
    }
    return nullptr;
}

void MaterialLibrary::initMaterialLibrary() {
    material_library["VernonDefaultMaterial"] = std::make_shared<BlinnPhongMaterial>();
    material_library["VernonDefaultPBRMaterial"] = std::make_shared<PBRMaterial>();
}

MaterialLibrary::~MaterialLibrary() { VLogging.getLogger("MaterialLib").VDebug("material deconstruct"); }

void MaterialLibrary::clearMaterialLibrary() { material_library.clear(); }

MaterialLibrary::MaterialLibrary() { VLogging.getLogger("MaterialLib").VDebug("material construct"); }

} // namespace Render
} // namespace Vernon

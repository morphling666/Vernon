#include "material.h"
#include "env.h"

using namespace std;
using namespace Eigen;

namespace Vernon {

MicrofacetBRDF::MicrofacetBRDF() {
    F0 = Vector3f(0.04, 0.04, 0.04);
    NDF = NULL;
}

MicrofacetBRDF::MicrofacetBRDF(double rough, double metal, NormalDistributionFunction *f) {
    F0 = Vector3f(0.04, 0.04, 0.04);
    metallic = metal;
    //F0 = mix(F0, albedo, metallic);
    roughness = rough;
    NDF = f;
}

Vector3f MicrofacetBRDF::computeBRDF(Vector3f &incident, Vector3f &outgoing, Vector3f &normal) {
    Vector3f n = normal.normalized();
    Vector3f light_dir = incident.normalized();
    Vector3f view_dir = outgoing.normalized();
    Vector3f h = (light_dir + view_dir).normalized();
    double h_dot_n = max(h.dot(n), 0.0f);
    double n_dot_v = max(n.dot(view_dir), 0.0f);
    double n_dot_l = max(n.dot(light_dir), 0.0f);

    return computeFresnelTerm(h_dot_n) * computeShadowMaskingTerm(n_dot_l, n_dot_v) *
           computeNormalDistribution(n, h) / max(4 * n_dot_v * n_dot_l, 0.001);
}

Vector3f MicrofacetBRDF::computeFresnelTerm(double h_dot_n) {
    Vector3f one(1.0, 1.0, 1.0);
    return F0 + (one - F0) * pow(1.0 - h_dot_n, 5);
}

double MicrofacetBRDF::computeShadowMaskingTerm(double l_dot_n, double v_dot_n) {
    //double k = pow(roughness + 1, 2) / 8;
    double k = pow(roughness, 2) / 2;
    double G_lh = l_dot_n / (l_dot_n * (1.0 - k) + k);
    double G_vh = v_dot_n / (v_dot_n * (1.0 - k) + k);
    return G_lh * G_vh;
}

double MicrofacetBRDF::computeNormalDistribution(Vector3f &n, Vector3f &h) {
    return NDF->compute(n, h, roughness);
}

CLASS_REGISTER(BlinnPhongMaterial)
CLASS_REGISTER(PBRMaterial)

Material::Material() {

}

Material::Material(const Material &material) {

}

Material &Material::operator=(const Material &material) {
    return *this;
}

void Material::setAttribute(const std::string &var_name, int attr) {
    attributes[var_name] = attr;
}

void Material::setShader(const std::string &mat_shader) {

}

void Material::loadUniformData() {

}

BlinnPhongMaterial::BlinnPhongMaterial() {
    type = BLINPHONG_MATERIAL;
    ka = Eigen::Vector3f(0.005, 0.005, 0.005);
    kd = Eigen::Vector3f(0.5, 0.5, 0.5);
    ks = Eigen::Vector3f(0.7937, 0.7937, 0.7937);
    base_color_factor.setOnes();
    emissive_factor.setZero();
}

BlinnPhongMaterial::BlinnPhongMaterial(const Eigen::Vector3f &ambient, const Eigen::Vector3f &diffuse,
                   const Eigen::Vector3f &specular) {
    type = BLINPHONG_MATERIAL;
    ka = ambient;
    kd = diffuse;
    ks = specular;
    base_color_factor.setOnes();
    emissive_factor.setZero();
}

BlinnPhongMaterial::BlinnPhongMaterial(const BlinnPhongMaterial &material) {
    type = material.type;
    ka = material.ka;
    kd = material.kd;
    ks = material.ks;
    ke = material.ke;
    Ni = material.Ni;
    Ns = material.Ns;
    d = material.d;
    illum = material.illum;
    map_Kd = material.map_Kd;
}

BlinnPhongMaterial &BlinnPhongMaterial::operator=(const BlinnPhongMaterial &material) {
    type = material.type;
    ka = material.ka;
    kd = material.kd;
    ks = material.ks;
    ke = material.ke;
    Ni = material.Ni;
    Ns = material.Ns;
    d = material.d;
    illum = material.illum;
    map_Kd = material.map_Kd;
    return *this;
}

PBRMaterial::PBRMaterial() {
    type = PBR_MATERIAL;
    roughness = 0.95;
    metallic = 1.0;
    base_color_factor.setOnes();
    emissive_factor.setZero();
    Texture tex;
    string name = vernon_base_dir + "models/pbr/Eu.png";
    EmuTextureId = tex.loadTexture(name);
    name = vernon_base_dir + "models/pbr/Eavg.png";
    EavgTextureId = tex.loadTexture(name);
}

PBRMaterial::PBRMaterial(float rough_, float metallic_) {
    type = PBR_MATERIAL;
    roughness = rough_;
    metallic = metallic_;
    base_color_factor.setOnes();
    emissive_factor.setZero();
    Texture tex;
    string name = vernon_base_dir + "models/pbr/Eu.png";
    EmuTextureId = tex.loadTexture(name);
    name = vernon_base_dir + "models/pbr/Eavg.png";
    EavgTextureId = tex.loadTexture(name);
}

PBRMaterial::PBRMaterial(const PBRMaterial &material) {
    type = material.type;
    base_color_factor = material.base_color_factor;
    emissive_factor = material.emissive_factor;
    strength = material.strength;
    roughness = material.roughness;
    metallic = material.metallic;
    EmuTextureId = material.EmuTextureId;
    EavgTextureId = material.EavgTextureId;
}

PBRMaterial &PBRMaterial::operator=(const PBRMaterial &material) {
    type = material.type;
    base_color_factor = material.base_color_factor;
    emissive_factor = material.emissive_factor;
    strength = material.strength;
    roughness = material.roughness;
    metallic = material.metallic;
    EmuTextureId = material.EmuTextureId;
    EavgTextureId = material.EavgTextureId;
    return *this;
}

std::unordered_map<std::string, std::shared_ptr<Material>> MaterialFactory::material_library;

void MaterialFactory::initMaterialFactory() {
    material_library["VernonDefaultMaterial"] = make_shared<BlinnPhongMaterial>();
    material_library["VernonDefaultPBRMaterial"] = make_shared<PBRMaterial>();
}

void MaterialFactory::registerMaterial(const std::string &name, const std::shared_ptr<Material> &material) {
    material_library[name] = material;
}

void MaterialFactory::printMaterials() {
    for(auto it = material_library.begin(); it != material_library.end(); ++it) {
        cout<<"material name: "<<it->first<<", material type: "<<it->second->type<<endl;
    }
}

}

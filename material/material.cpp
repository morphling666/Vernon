#include "material.h"
using namespace std;
using namespace Eigen;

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

Material::Material() {
    ka = Eigen::Vector3f(0.005, 0.005, 0.005);
    kd = Eigen::Vector3f(0.5, 0.5, 0.5);
    ks = Eigen::Vector3f(0.7937, 0.7937, 0.7937);
    roughness = 0.95;
    metallic = 1.0;
    base_color_factor.setOnes();
    emissive_factor.setZero();
    sim_elem = NULL;
    Texture tex;
    string name = "models/pbr/Eu.png";
    EmuTextureId = tex.loadTexture(name);
    name = "models/pbr/Eavg.png";
    EavgTextureId = tex.loadTexture(name);
//    string name = "models/pbr/GGX_E_LUT.png";
//    EmuTextureId = tex.loadTexture(name);
//    name = "models/pbr/GGX_Eavg_LUT.png";
//    EavgTextureId = tex.loadTexture(name);
}

Material::Material(Eigen::Vector3f &ambient, Eigen::Vector3f &diffuse,
                   Eigen::Vector3f &specular, PhysicalElement *pe) {
    ka = ambient;
    kd = diffuse;
    ks = specular;
    roughness = 0.95;
    metallic = 1.0;
    base_color_factor.setOnes();
    emissive_factor.setZero();
    sim_elem = pe;
    Texture tex;
    string name = "models/pbr/Eu.png";
    EmuTextureId = tex.loadTexture(name);
    name = "models/pbr/Eavg.png";
    EavgTextureId = tex.loadTexture(name);
//    string name = "models/pbr/GGX_E_LUT.png";
//    EmuTextureId = tex.loadTexture(name);
//    name = "models/pbr/GGX_Eavg_LUT.png";
//    EavgTextureId = tex.loadTexture(name);
}


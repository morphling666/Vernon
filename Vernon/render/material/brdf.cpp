#include "brdf.h"

namespace vernon {
namespace render {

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

} // namespace render
} // namespace vernon
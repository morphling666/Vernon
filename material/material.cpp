#include "material.h"
using namespace std;
using namespace Eigen;

MicrofacetBRDF::MicrofacetBRDF() {
    GGX *ggx = new GGX();
    R0 = pow((n1 - n2) / (n1 + n2), 2);
    NDF = ggx;
}

MicrofacetBRDF::MicrofacetBRDF(float above, float below, double rough, NormalDistributionFunction *f) {
    n1 = above;
    n2 = below;
    R0 = pow((n1 - n2) / (n1 + n2), 2);
    roughness = rough;
    NDF = f;
}

double MicrofacetBRDF::computeBRDF(Vector3f &incident, Vector3f &outgoing, Vector3f &normal) {
    Vector3f n = normal;
    Vector3f h = ((incident + outgoing) / 2).normalized();
    return computeFresnelTerm(incident, outgoing) * computeShadowMaskingTerm(incident, outgoing) *
            computeNormalDistribution(n, h) / (4 * n.dot(incident) * n.dot(outgoing));
}

double MicrofacetBRDF::computeFresnelTerm(Vector3f &incident, Vector3f &outgoing) {
    Vector3f middle = (incident + outgoing) / 2.0;
    return R0 + (1.0 - R0) * pow(1.0 - cos(incident.normalized().dot(middle.normalized())), 5);
}

double MicrofacetBRDF::computeShadowMaskingTerm(Vector3f &incident, Vector3f &outgoing) {
    double k = pow(roughness + 1, 2) / 8;
    Vector3f h = ((incident + outgoing) / 2).normalized();
    double G_lh = incident.dot(h) / (incident.dot(h) * (1 - k) + k);
    double G_vh = outgoing.dot(h) / (outgoing.dot(h) * (1 - k) + k);
    return G_lh * G_vh;
}

double MicrofacetBRDF::computeNormalDistribution(Vector3f &n, Vector3f &h) {
    return NDF->compute(n, h, roughness);
}

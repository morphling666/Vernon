#include "sample_algorithm.h"
using namespace std;
using namespace Eigen;

namespace Vernon {

SampleAlgorithm::SampleAlgorithm()
{

}

float SampleAlgorithm::Rand1(float p) {
    p = fract(p * 0.1031);
    p *= p + 33.33;
    p *= p + p;
    return fract(p);
}

float SampleAlgorithm::fract(float v) {
    return v - std::floor(v);
}

Eigen::Vector3f SampleAlgorithm::fract(Eigen::Vector3f &v) {
    Eigen::Vector3f v_fract(fract(v.x()),
                            fract(v.y()),
                            fract(v.z()));
    return v_fract;
}

float SampleAlgorithm::InitRand(Eigen::Vector2f &uv) {
    Eigen::Vector3f v = Eigen::Vector3f(uv.x(), uv.y(), uv.x()) * 0.1031;
    Eigen::Vector3f p3  = fract(v);
    Eigen::Vector3f tmp(p3.y() + 33.33, p3.z() + 33.33, p3.x() + 33.33);
    float d = p3.dot(tmp);
    p3 += Eigen::Vector3f(d, d, d);
    return fract((p3.x() + p3.y()) * p3.z());
}

Eigen::Vector2f SampleAlgorithm::Rand2(float p) {
    return Eigen::Vector2f(Rand1(p), Rand1(p));
}

std::vector<SamplePoint> SampleAlgorithm::SampleHemisphereCos(int sample_num) {
    const int sample_side = static_cast<int>(floor(sqrt(sample_num)));
    vector<SamplePoint> sample_points;
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> rng(0.0, 1.0);
    for (int t = 0; t < sample_side; t++) {
        for (int p = 0; p < sample_side; p++) {
            SamplePoint sp;
            double samplex = (t + rng(gen)) / sample_side;
            double sampley = (p + rng(gen)) / sample_side;

            double theta = 0.5f * acos(1 - 2*samplex);
            double phi =  2 * M_PI * sampley;
            sp.points = Vector3f(sin(theta) * cos(phi), sin(theta) * sin(phi), cos(theta));
            sp.pdf = sp.points.z() / M_PI;

            sample_points.emplace_back(sp);
        }
    }
    return sample_points;
}

void SampleAlgorithm::LocalBasis(Vector3f &n, Vector3f &b1, Vector3f &b2) {
    float sign_ = sign_utils(n.z());
    if (n.z() == 0.0) {
        sign_ = 1.0;
    }
    float a = -1.0 / (sign_ + n.z());
    float b = n.x() * n.y() * a;
    b1 = Vector3f(1.0 + sign_ * n.x() * n.x() * a, sign_ * b, -sign_ * n.x());
    b2 = Vector3f(b, sign_ + n.y() * n.y() * a, -n.y());
}

Eigen::Vector2f SampleAlgorithm::Hammersley(uint32_t i, uint32_t N) { // 0-1
    uint32_t bits = (i << 16u) | (i >> 16u);
    bits = ((bits & 0x55555555u) << 1u) | ((bits & 0xAAAAAAAAu) >> 1u);
    bits = ((bits & 0x33333333u) << 2u) | ((bits & 0xCCCCCCCCu) >> 2u);
    bits = ((bits & 0x0F0F0F0Fu) << 4u) | ((bits & 0xF0F0F0F0u) >> 4u);
    bits = ((bits & 0x00FF00FFu) << 8u) | ((bits & 0xFF00FF00u) >> 8u);
    float rdi = float(bits) * 2.3283064365386963e-10;
    return {float(i) / float(N), rdi};
}

}

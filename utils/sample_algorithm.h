#ifndef SAMPLEALGORITHM_H
#define SAMPLEALGORITHM_H

#include <eigen3/Eigen/Eigen>
#include "utils.h"
#include <random>

namespace Vernon {

struct SamplePoint{
    Eigen::Vector3f points;
    float pdf;
};

class SampleAlgorithm
{
public:
    SampleAlgorithm();
    static float Rand1(float p);
    static float fract(float v);
    static Eigen::Vector3f fract(Eigen::Vector3f &v);
    static float InitRand(Eigen::Vector2f &uv);
    static Eigen::Vector2f Rand2(float p);
    static std::vector<SamplePoint> SampleHemisphereCos(int sample_num);
    static Eigen::Vector2f Hammersley(uint32_t i, uint32_t N);
    static void LocalBasis(Eigen::Vector3f &n, Eigen::Vector3f &b1, Eigen::Vector3f &b2);
};

}

#endif // SAMPLEALGORITHM_H

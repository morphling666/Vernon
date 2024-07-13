#include "brdf.h"
#include "macro.h"
#include "pbr_precompute.h"
#include "utils/sample_algorithm.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/opencv.hpp>

namespace Vernon {
namespace Render {

Eigen::Vector3f PBRPrecompute::computeIntegrate(float o_dot_n, float roughness) {
    Eigen::Vector3f outgoing(sqrt(1.0 - o_dot_n * o_dot_n), 0.0, o_dot_n);
    int sample_num = 1024;
    Eigen::Vector3f n(0, 0, 1);
    Eigen::Vector3f energy(0.0, 0.0, 0.0);
    GGX ggx;
    MicrofacetBRDF brdf(roughness, 1.0, &ggx);
    Eigen::Vector3f v = outgoing.normalized();
    float v_dot_n = std::max(v.dot(n), 0.0f);
    if (0) {
        std::vector<Utils::SamplePoint> samples = Utils::SampleAlgorithm::SampleHemisphereCos(sample_num);
        for (size_t i = 0; i < samples.size(); ++i) {
            Eigen::Vector3f dir = samples[i].points.normalized();
            Eigen::Vector3f h = (dir + v).normalized();
            float l_dot_n = std::max(n.dot(dir), 0.0f);
            energy += Eigen::Vector3f(1.0, 1.0, 1.0) * brdf.computeShadowMaskingTerm(l_dot_n, v_dot_n) *
                      brdf.computeNormalDistribution(n, h) * l_dot_n /
                      (std::max(4.0f * l_dot_n * v_dot_n, 0.001f) * samples[i].pdf);
        }
        energy /= samples.size();
    } else {
        float alpha = roughness * roughness;
        for (int i = 0; i < sample_num; ++i) {
            Eigen::Vector2f Xi = Utils::SampleAlgorithm::Hammersley(i, sample_num);
            float phi = 2.0f * M_PI * Xi.x();
            float cosTheta = std::sqrt((1.0f - Xi.y()) / (1.0f + (alpha * alpha - 1.0f) * Xi.y()));
            float sinTheta = std::sqrt(1.0f - cosTheta * cosTheta);

            Eigen::Vector3f h(sinTheta * std::cos(phi), sinTheta * std::sin(phi), cosTheta);

            Eigen::Vector3f T;
            Eigen::Vector3f B;
            Utils::SampleAlgorithm::LocalBasis(n, T, B);

            h = (T * h.x() + B * h.y() + n * h.z()).normalized();
            Eigen::Vector3f dir = (2 * h.dot(v) * h - v).normalized();
            float l_dot_n = std::max(n.dot(dir), 0.0f);

            float weight = v.dot(h) * brdf.computeShadowMaskingTerm(l_dot_n, v_dot_n) / (v_dot_n * h.dot(n));
            energy += Eigen::Vector3f(1.0, 1.0, 1.0) * weight;
        }
        energy /= sample_num;
    }
    return energy;
}

PBRPrecompute::PBRPrecompute() {}

void PBRPrecompute::preComputeEnergy(std::string &picture, int resolute) {
    cv::Mat img(resolute, resolute, CV_8UC3);
    float interval = 1.0 / resolute;
    if (0) {
        for (int i = 0; i < resolute; ++i) {
            float roughness = (static_cast<float>(i) + 0.5) * interval;
            for (int j = 0; j < resolute; ++j) {
                float o_dot_n = (static_cast<float>(j) + 0.5) * interval;
                Eigen::Vector3f energy = computeIntegrate(o_dot_n, roughness);
                img.at<cv::Vec3b>(resolute - i - 1, j)[0] = static_cast<uint8_t>(energy.x() * 255.0);
                img.at<cv::Vec3b>(resolute - i - 1, j)[1] = static_cast<uint8_t>(energy.y() * 255.0);
                img.at<cv::Vec3b>(resolute - i - 1, j)[2] = static_cast<uint8_t>(energy.z() * 255.0);
            }
        }
    } else {
        for (int i = 0; i < resolute; ++i) {
            float roughness = (static_cast<float>(i) + 0.5) * interval;
            for (int j = 0; j < resolute; ++j) {
                float o_dot_n = (static_cast<float>(j) + 0.5) * interval;

                Eigen::Vector3f energy = computeIntegrate(o_dot_n, roughness);
                img.at<cv::Vec3b>(resolute - i - 1, j)[0] = static_cast<uint8_t>(energy.x() * 255.0);
                img.at<cv::Vec3b>(resolute - i - 1, j)[1] = static_cast<uint8_t>(energy.y() * 255.0);
                img.at<cv::Vec3b>(resolute - i - 1, j)[2] = static_cast<uint8_t>(energy.z() * 255.0);
                //                img.at<Vec3b>(i, j)[0] = static_cast<uint8_t>(energy.x() * 255.0);
                //                img.at<Vec3b>(i, j)[1] = static_cast<uint8_t>(energy.y() * 255.0);
                //                img.at<Vec3b>(i, j)[2] = static_cast<uint8_t>(energy.z() * 255.0);
            }
        }
    }
    cv::imwrite(picture, img);
}

Eigen::Vector3f PBRPrecompute::IntegrateEmu(Eigen::Vector3f &outgoing, float roughness, float o_dot_n,
                                            Eigen::Vector3f &Ei) {
    Eigen::Vector3f Eavg(0.0f, 0.0f, 0.0f);
    const int sample_count = 1024;
    Eigen::Vector3f n(0.0, 0.0, 1.0);
    float alpha = roughness * roughness;
    Eigen::Vector3f v = outgoing.normalized();
    float v_dot_n = o_dot_n;
    for (int i = 0; i < sample_count; i++) {
        Eigen::Vector2f Xi = Utils::SampleAlgorithm::Hammersley(i, sample_count);
        float phi = 2.0f * M_PI * Xi.x();
        float cosTheta = std::sqrt((1.0f - Xi.y()) / (1.0f + (alpha * alpha - 1.0f) * Xi.y()));
        float sinTheta = std::sqrt(1.0f - cosTheta * cosTheta);

        Eigen::Vector3f h(sinTheta * std::cos(phi), sinTheta * std::sin(phi), cosTheta);

        Eigen::Vector3f T;
        Eigen::Vector3f B;
        Utils::SampleAlgorithm::LocalBasis(n, T, B);

        h = (T * h.x() + B * h.y() + n * h.z()).normalized();
        Eigen::Vector3f l = (2 * h.dot(v) * h - v).normalized();
        float l_dot_n = std::max(n.dot(l), 0.0f);

        Eavg += 2.0 * Ei * l_dot_n;

        // TODO: To calculate Eavg here - Bonus 1
    }

    return Eavg / sample_count;
}

void PBRPrecompute::preComputeEnergyAverage(std::string &picture, int resolute) {
    cv::Mat img(resolute, resolute, CV_8UC3);
    float interval = 1.0 / resolute;
    for (int i = 0; i < resolute; ++i) {
        float roughness = (static_cast<float>(i) + 0.5) * interval;
        Eigen::Vector3f energy(0.0, 0.0, 0.0);
        Eigen::Vector3f Eavg(0.0, 0.0, 0.0);
        for (int j = 0; j < resolute; ++j) {
            float o_dot_n = (static_cast<float>(j) + 0.5) * interval;
            Eigen::Vector3f outgoing(sqrt(1.0 - o_dot_n * o_dot_n), 0.0, o_dot_n);
            energy = computeIntegrate(o_dot_n, roughness);
            Eavg += 2 * energy * o_dot_n * interval;
            // Eavg += IntegrateEmu(outgoing, roughness, o_dot_n, energy) * interval;
        }

        for (int j = 0; j < resolute; ++j) {
            img.at<cv::Vec3b>(resolute - i - 1, j)[0] = static_cast<uint8_t>(Eavg.x() * 255.0);
            img.at<cv::Vec3b>(resolute - i - 1, j)[1] = static_cast<uint8_t>(Eavg.y() * 255.0);
            img.at<cv::Vec3b>(resolute - i - 1, j)[2] = static_cast<uint8_t>(Eavg.z() * 255.0);
            //            img.at<Vec3b>(i, j)[0] = static_cast<uint8_t>(Eavg.x() * 255.0);
            //            img.at<Vec3b>(i, j)[1] = static_cast<uint8_t>(Eavg.y() * 255.0);
            //            img.at<Vec3b>(i, j)[2] = static_cast<uint8_t>(Eavg.z() * 255.0);
        }
    }
    cv::imwrite(picture, img);
}

} // namespace Render
} // namespace Vernon

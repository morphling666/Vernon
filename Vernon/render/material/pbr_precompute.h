#ifndef PBRPRECOMPUTE_H
#define PBRPRECOMPUTE_H

#include <Eigen/Eigen>
#include <string>

namespace vernon {
namespace render {

class PBRPrecompute {
public:
    PBRPrecompute();
    static void preComputeEnergy(std::string &picture, int resolute);
    static void preComputeEnergyAverage(std::string &picture, int resolute);

private:
    static Eigen::Vector3f computeIntegrate(float o_dot_n, float roughness);
    static Eigen::Vector3f IntegrateEmu(Eigen::Vector3f &outgoing, float roughness, float o_dot_n, Eigen::Vector3f &Ei);
};

} // namespace render
} // namespace vernon

#endif // PBRPRECOMPUTE_H

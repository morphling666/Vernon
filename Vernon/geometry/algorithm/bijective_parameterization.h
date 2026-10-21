#ifndef VERNON_GEOMETRY_BIJECTIVE_PARAMETERIZATION_H
#define VERNON_GEOMETRY_BIJECTIVE_PARAMETERIZATION_H

#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Core>
#include <array>
#include <string>
#include <vector>

namespace vernon::geometry {

/// \brief A connected, consistently oriented (ccw) manifold triangle mesh of genus 0 with at least one boundary loop:
/// a disk, or a disk with holes. Every vertex belongs to a triangle.
struct ParameterizationChart {
    std::vector<Eigen::Vector3d> positions;
    std::vector<std::array<u32, 3>> triangles;
};

struct BijectiveParameterizationOptions {
    /// \brief 0 returns the initial Tutte embedding
    u32 max_iterations{5000};
};

/// \brief Locally injective, overlap-free uv coordinates of the chart's vertices that minimize the symmetric Dirichlet
/// distortion, by Su, Ye, Liu and Fu 2020, "Efficient Bijective Parameterizations": Newton steps with the composite
/// majorization proxy Hessian (Shtengel et al. 2017) and progressive reference triangles (Liu et al. 2018), started
/// from a Tutte embedding into a circle, with the boundary kept from self-overlapping by a coarse triangulated shell
/// around the chart and a barrier on the shell's outer frame. The uv area approximates the surface area.
Result<std::vector<Eigen::Vector2d>, std::string>
parameterizeBijective(const ParameterizationChart &chart, const BijectiveParameterizationOptions &options = {});

/// \brief area-weighted mean over the triangles of sigma0^2 + sigma1^2 + sigma0^-2 + sigma1^-2 (4 for an isometry);
/// +infinity when a triangle is flipped or degenerate in uv
f64 symmetricDirichletDistortion(const ParameterizationChart &chart, const std::vector<Eigen::Vector2d> &uvs);

} // namespace vernon::geometry

#endif

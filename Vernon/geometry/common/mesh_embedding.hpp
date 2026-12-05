#ifndef VERNON_GEOMETRY_COMMON_MESH_EMBEDDING_HPP
#define VERNON_GEOMETRY_COMMON_MESH_EMBEDDING_HPP

#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Eigen>

#include <string>
#include <vector>

namespace vernon::geometry {

/// \brief Points carried by particles, as a deformable's render mesh rides on its simulation mesh
/// (physics/deformable_derivation.h `DerivedDeformableAsset::embeddings`). Point i lies at
/// `sum_k weights[i][k] * x[corners[i][k]]` plus `offsets[i]` turned by the least rotation from `axes[i]` to
/// `x[corners[i][2]] - x[corners[i][1]]`, unturned for a zero axis. `rings[i]` names four points (a, b, c, d) whose
/// placed positions give point i's normal `cross(p_a - p_c, p_b - p_d)` and tangent `p_a - p_c`.
struct MeshEmbedding {
    u32 particles{};
    std::vector<Eigen::Vector4i> corners;
    std::vector<Eigen::Vector4f> weights;
    std::vector<Eigen::Vector3f> offsets;
    std::vector<Eigen::Vector3f> axes;
    std::vector<Eigen::Vector4i> rings;

    usize pointCount() const { return corners.size(); }

    /// \brief every column has a row per point, corners name particles and rings name points, and the values are
    /// finite
    Result<Unit, std::string> validate() const {
        const usize n = corners.size();
        if (n == 0 || particles == 0) {
            return Err(std::string("a mesh embedding has points and particles"));
        }
        if (weights.size() != n || offsets.size() != n || axes.size() != n || rings.size() != n) {
            return Err("a mesh embedding's columns do not all have its " + std::to_string(n) + " points");
        }
        for (usize i = 0; i < n; ++i) {
            if ((corners[i].array() < 0).any() || (corners[i].array() >= static_cast<i32>(particles)).any()) {
                return Err("embedded point " + std::to_string(i) + " blends a particle that does not exist");
            }
            if ((rings[i].array() < 0).any() || (rings[i].array() >= static_cast<i32>(n)).any()) {
                return Err("embedded point " + std::to_string(i) + " rings a point that does not exist");
            }
            if (!weights[i].allFinite() || !offsets[i].allFinite() || !axes[i].allFinite()) {
                return Err("embedded point " + std::to_string(i) + " has a weight, offset or axis that is not finite");
            }
        }
        return Ok(unit);
    }
};

} // namespace vernon::geometry

#endif

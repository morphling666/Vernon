#ifndef VERNON_GEOMETRY_COMMON_SPARSE_SDF_H
#define VERNON_GEOMETRY_COMMON_SPARSE_SDF_H

#include "geometry/surface_mesh/surface_mesh.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Core>
#include <array>
#include <string>
#include <utility>
#include <vector>

namespace vernon::geometry {

/// \brief A signed distance field in its shape's frame, negative inside, sparse in bricks; the format of
/// `engine/physics/sdf.py`, which the physics kernels sample (specs/physics/design.md, "Signed distance fields").
///
/// The field covers a box from `low()` of `bricks() * brick` cells of size `h()` per axis. A coarse grid holds the
/// distance at every brick corner. A stored brick holds the distance at each of its `brick_side^3` cell corners and
/// exists only where a point may lie within `band()` of the surface. A point in a stored brick samples it trilinearly,
/// a point in another brick the coarse grid, and a point outside the box the box's nearest point plus its distance to
/// it. Every sample is an exact distance, so a brick equals the coarse grid at its corners and its neighbors on shared
/// faces.
class SparseSdf {
public:
    static constexpr i32 brick = 8;
    /// samples along a brick's edge
    static constexpr i32 brick_side = brick + 1;
    static constexpr i32 brick_samples = brick_side * brick_side * brick_side;
    /// cells along the longest axis of a field's mesh by default
    static constexpr i32 resolution = 64;

    struct Sample {
        f64 distance;
        Eigen::Vector3d gradient;
    };

    /// \brief The field of a closed triangle mesh of `resolution` cells along its longest axis, with bricks wherever a
    /// point lies within `band` of the surface (two cells by default). A sample's sign is the generalized winding
    /// number's (Jacobson et al. 2013), so either orientation of a consistently oriented mesh cooks the same field.
    static Result<SparseSdf, std::string> cook(const std::vector<Eigen::Vector3d> &vertices,
                                               const std::vector<std::array<u32, 3>> &faces, i32 cells = resolution,
                                               Option<f64> band = none);
    /// \brief the field of a closed surface mesh's faces split by `faceTriangles`
    static Result<SparseSdf, std::string> cook(const SurfaceMesh &mesh, i32 cells = resolution,
                                               Option<f64> band = none);

    /// \brief A field from its arrays, as `cook` makes them or a cooked file holds them; Err when `validate` fails.
    static Result<SparseSdf, std::string> fromParts(const Eigen::Vector3d &low, f64 h, const Eigen::Vector3i &bricks,
                                                    f64 band, std::vector<f64> coarse, std::vector<i32> index,
                                                    std::vector<f64> samples);

    const Eigen::Vector3d &low() const { return low_; }
    Eigen::Vector3d high() const { return low_ + (bricks_.cast<f64>() * (brick * h_)); }
    f64 h() const { return h_; }
    const Eigen::Vector3i &bricks() const { return bricks_; }
    f64 band() const { return band_; }
    usize brickCount() const { return samples_.size() / brick_samples; }
    /// the distance at each brick corner, x fastest then y then z
    const std::vector<f64> &coarse() const { return coarse_; }
    /// per brick, x fastest then y then z, its row of samples, -1 for none
    const std::vector<i32> &index() const { return index_; }
    /// per stored brick its `brick_samples` distances, x fastest then y then z
    const std::vector<f64> &samples() const { return samples_; }

    Sample sample(const Eigen::Vector3d &point) const;

    /// \brief The arrays match the bricks, the index names each sample row once, every sample is finite, and every
    /// brick agrees with the coarse grid at its corners and with stored neighbors on shared faces.
    Result<Unit, std::string> validate() const;

private:
    SparseSdf() = default;

    Eigen::Vector3d low_{Eigen::Vector3d::Zero()};
    f64 h_{0};
    Eigen::Vector3i bricks_{Eigen::Vector3i::Zero()};
    f64 band_{0};
    std::vector<f64> coarse_;
    std::vector<i32> index_;
    std::vector<f64> samples_;
};

/// \brief a surface mesh's points, and its faces split by `faceTriangles` as corner triples
std::pair<std::vector<Eigen::Vector3d>, std::vector<std::array<u32, 3>>> splitTriangles(const SurfaceMesh &mesh);

/// \brief The signed distance from `point` to a closed triangle mesh, by its closest triangle and winding number.
f64 signedDistance(const Eigen::Vector3d &point, const std::vector<Eigen::Vector3d> &vertices,
                   const std::vector<std::array<u32, 3>> &faces);

} // namespace vernon::geometry

#endif

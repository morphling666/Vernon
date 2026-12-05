#ifndef VERNON_GEOMETRY_COMMON_SDF_SHAPE_H
#define VERNON_GEOMETRY_COMMON_SDF_SHAPE_H

#include "geometry/common/bound.hpp"
#include "geometry/common/sparse_sdf.h"

#include <memory>

namespace vernon::geometry {

/// \brief A collision shape of a closed mesh in its local space, the format of `engine/physics/sdf.py` `SdfShape`: its
/// field, and points on its surface that other shapes' distances test, ordered so each run of `point_chunk` lies
/// close together under its chunk's bounding sphere. Copies share the data.
class SdfShape {
public:
    static constexpr usize point_chunk = 32;

    struct Chunk {
        Eigen::Vector3d center;
        f64 radius;
    };

    /// \brief The field of a closed mesh (`SparseSdf::cook`) with surface points `spacing` apart, two cells by
    /// default.
    static Result<SdfShape, std::string> cook(SurfaceMesh mesh, i32 cells = SparseSdf::resolution,
                                              Option<f64> band = none, Option<f64> spacing = none);
    /// \brief A shape of a mesh and the field cooked from it, its surface points `spacing` apart; Err when `validate`
    /// fails.
    static Result<SdfShape, std::string> fromParts(SurfaceMesh mesh, SparseSdf field, f64 spacing);

    const SurfaceMesh &mesh() const { return data_->mesh; }
    const SparseSdf &field() const { return data_->field; }
    f64 spacing() const { return data_->spacing; }
    const std::vector<Eigen::Vector3d> &points() const { return data_->points; }
    const std::vector<Chunk> &chunks() const { return data_->chunks; }
    /// the half box about the shape's origin that holds the mesh
    const Eigen::Vector3d &extent() const { return data_->extent; }
    AxisAlignedBound3f aabb() const {
        const Eigen::Vector3f extent = data_->extent.cast<f32>();
        return AxisAlignedBound3f(-extent, extent);
    }

    /// \brief The field is valid, and every point lies in its chunk's sphere, in the extent, and within a cell of the
    /// field's zero level.
    Result<Unit, std::string> validate() const;

private:
    struct Data {
        SurfaceMesh mesh;
        SparseSdf field;
        f64 spacing;
        std::vector<Eigen::Vector3d> points;
        std::vector<Chunk> chunks;
        Eigen::Vector3d extent;
    };

    explicit SdfShape(std::shared_ptr<const Data> data) : data_(std::move(data)) {}
    static SdfShape build(SurfaceMesh mesh, SparseSdf field, f64 spacing, const std::vector<Eigen::Vector3d> &vertices,
                          const std::vector<std::array<u32, 3>> &faces);

    std::shared_ptr<const Data> data_;
};

/// \brief Points on a triangle mesh about `spacing` apart, as `sdf.py` `surface_points` picks them: every vertex a
/// face uses, so corners are kept, then per cube of side `spacing` that holds no earlier point the first of a denser
/// sampling of the triangles at half the spacing; ordered along a Z curve over those cubes.
std::vector<Eigen::Vector3d> surfacePoints(const std::vector<Eigen::Vector3d> &vertices,
                                           const std::vector<std::array<u32, 3>> &faces, f64 spacing);

} // namespace vernon::geometry

#endif

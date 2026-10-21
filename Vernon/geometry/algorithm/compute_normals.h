#ifndef VERNON_GEOMETRY_COMPUTE_NORMALS_H
#define VERNON_GEOMETRY_COMPUTE_NORMALS_H

#include "geometry/surface_mesh/mesh_operator.h"

namespace vernon::geometry {

/// \brief Corner normals: the corners of a point form smooth groups across the edges whose faces' normals are at
/// most `max_smooth_angle` (radians) apart; each corner gets the angle-weighted mean of its group's face normals
/// (Thurmer and Wuthrich 1998). 0 gives flat shading, pi smooth shading everywhere.
class ComputeNormals final : public MeshOperator {
public:
    explicit ComputeNormals(f32 max_smooth_angle) : max_smooth_angle_(max_smooth_angle) {}

    std::string name() const override { return "ComputeNormals"; }
    std::vector<AttributeKey> reads() const override;
    std::vector<AttributeKey> writes() const override;
    bool navigatesAdjacency() const override { return true; }
    Result<Unit, std::string> run(SurfaceMesh &mesh) const override;

private:
    f32 max_smooth_angle_;
};

} // namespace vernon::geometry

#endif
